// 所有回调在同一单线程执行器中串行处理，只有已接受的扫描任务可以发布目标。
#include "behavior_manager/action/gimbal_scan.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "rmoss_interfaces/msg/gimbal.hpp"
#include "behavior_manager/struct_typedef.h"

#include <algorithm>
#include <atomic>
#include <csignal>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>

// pitch 软限位；yaw 支持多圈，不限制位置角度
static constexpr fp32 PITCH_MIN = -0.46f;
static constexpr fp32 PITCH_MAX =  0.46f;

// 软件速度上限，不代表机械极限
static constexpr fp32 MAX_YAW_SPEED = 10.0f;
static constexpr fp32 MAX_PITCH_SPEED = 1.0f;

using namespace std::chrono_literals;

// 在 ROS 上下文失效前结束活动 Goal，避免析构时再尝试发送结果。
static std::atomic_flag stop_requested{};

static void request_stop(int)
{
    stop_requested.test_and_set();
}

// 按名称匹配两个目标关节，避免真实反馈与仿真反馈的关节排列不同而读错角度。
static bool read_gimbal_position(
    const sensor_msgs::msg::JointState &msg,
    fp64 &pitch_position,
    fp64 &yaw_position)
{
    if (msg.name.size() != msg.position.size() ||
        msg.position.size() < 2)
    {
        return false;
    }

    bool found_pitch = false;
    bool found_yaw = false;

    for (std::size_t i = 0; i < msg.name.size(); ++i)
    {
        if (msg.name[i] == "gimbal_pitch_joint")
        {
            // 同一个目标关节不能重复出现
            if (found_pitch)
            {
                return false;
            }

            pitch_position = msg.position[i];
            found_pitch = true;
        }
        else if (msg.name[i] == "gimbal_yaw_joint")
        {
            if (found_yaw)
            {
                return false;
            }

            yaw_position = msg.position[i];
            found_yaw = true;
        }
    }

    return found_pitch && found_yaw &&
           std::isfinite(pitch_position) &&
           std::isfinite(yaw_position);
}


class GimbalScanServer : public rclcpp::Node
{
    using Scan = behavior_manager::action::GimbalScan;
    using Handle = rclcpp_action::ServerGoalHandle<Scan>;
    using JointState = sensor_msgs::msg::JointState;
    using Gimbal = rmoss_interfaces::msg::Gimbal;
    using Clock = std::chrono::steady_clock;
    static constexpr auto FEEDBACK_TIMEOUT = 200ms;
    static constexpr auto START_TIMEOUT = 2s;

    struct Angles
    {
        double pitch{0.0};
        double yaw{0.0};
    };

public:
    GimbalScanServer() : Node("gimbal_scan_server")
    {
        using namespace std::placeholders;
        state_sub_ = create_subscription<JointState>(
            "serial/gimbal_joint_state", 1, std::bind(&GimbalScanServer::onJointState, this, _1));
        // Gazebo 的位置控制器用云台 IMU 多圈角闭环。底盘转动后它与关节角不同。
        // 保留 joint_states 作为仿真反馈心跳，避免控制器重复发布旧角度掩盖断流。
        const auto topic = declare_parameter<std::string>("gimbal_controller_state_topic", "");
        if (!topic.empty())
        {
            controller_sub_ = create_subscription<Gimbal>(
                topic, 5, std::bind(&GimbalScanServer::onControllerState, this, _1));
        }
        command_pub_ = create_publisher<JointState>("cmd_gimbal_joint", 1);
        server_ = rclcpp_action::create_server<Scan>(
            this, "gimbal_scan",
            std::bind(&GimbalScanServer::onGoal, this, _1, _2),
            std::bind(&GimbalScanServer::onCancel, this, _1),
            std::bind(&GimbalScanServer::onAccepted, this, _1));
        timer_ = create_wall_timer(10ms, std::bind(&GimbalScanServer::update, this));
    }

    void stop()
    {
        if (active_)
        {
            holdIfFresh();
            finish("云台扫描服务退出");
        }
    }

private:
    bool jointsFresh() const
    {
        return last_joint_ && Clock::now() - *last_joint_ <= FEEDBACK_TIMEOUT;
    }

    bool fresh() const
    {
        return jointsFresh() && (!controller_sub_ ||
            (controller_ready_ && Clock::now() - *last_controller_ <= FEEDBACK_TIMEOUT));
    }

    void holdIfFresh()
    {
        // 位置指令不能用零角度停车。未开始扫描时不接管云台。
        if (!waiting_ && fresh())
        {
            publishTarget(measured_, now());
        }
    }

    void onJointState(const JointState &msg)
    {
        Angles sample;
        if (!read_gimbal_position(msg, sample.pitch, sample.yaw) ||
            sample.pitch < PITCH_MIN || sample.pitch > PITCH_MAX ||
            std::abs(sample.yaw) > std::numeric_limits<float>::max())
        {
            // 无效反馈不能刷新超时计时器，也不能用于建立保持目标。
            return;
        }
        last_joint_ = Clock::now();
        if (!controller_sub_)
        {
            measured_ = sample;
        }
    }

    void onControllerState(const Gimbal &msg)
    {
        if (std::isfinite(msg.yaw) && std::isfinite(msg.pitch) &&
            msg.pitch >= PITCH_MIN && msg.pitch <= PITCH_MAX)
        {
            // Gazebo 控制器仅以 10 Hz 发布。启动时等到连续两帧再接管，
            // 避免 DDS 发现期间只收到孤立的一帧就开始积分。
            const auto wall = Clock::now();
            controller_ready_ = last_controller_ && wall - *last_controller_ <= FEEDBACK_TIMEOUT;
            last_controller_ = wall;
            measured_ = {msg.pitch, msg.yaw};
        }
    }

    rclcpp_action::GoalResponse onGoal(
        const rclcpp_action::GoalUUID &, std::shared_ptr<const Scan::Goal> goal)
    {
        if (active_)
        {
            RCLCPP_WARN(get_logger(), "已有云台扫描任务，拒绝抢占");
            return rclcpp_action::GoalResponse::REJECT;
        }

        // 拒绝越界参数，避免静默改变请求的扫描区间或速度。
        if (!std::isfinite(goal->yaw_speed) || !std::isfinite(goal->pitch_speed) ||
            std::abs(goal->yaw_speed) > MAX_YAW_SPEED ||
            std::abs(goal->pitch_speed) > MAX_PITCH_SPEED ||
            !(PITCH_MIN <= goal->pitch_min && goal->pitch_min < goal->pitch_max &&
              goal->pitch_max <= PITCH_MAX))
        {
            RCLCPP_WARN(get_logger(), "云台扫描速度或俯仰区间无效");
            return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse onCancel(std::shared_ptr<Handle> handle)
    {
        return handle == active_ ? rclcpp_action::CancelResponse::ACCEPT
                                 : rclcpp_action::CancelResponse::REJECT;
    }

    void onAccepted(std::shared_ptr<Handle> handle)
    {
        active_ = handle;
        waiting_ = true;
        deadline_ = Clock::now() + START_TIMEOUT;
    }

    void publishTarget(const Angles &angles, const rclcpp::Time &stamp)
    {
        JointState msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = "gimbal_pitch_odom_joint";
        msg.name = {"gimbal_pitch_joint", "gimbal_yaw_joint"};
        msg.position = {angles.pitch, angles.yaw};
        command_pub_->publish(msg);
    }

    void finish(const std::string &message)
    {
        auto result = std::make_shared<Scan::Result>();
        result->success = false;
        result->message = message;
        if (active_->is_canceling())
        {
            active_->canceled(result);
            RCLCPP_INFO(get_logger(), "%s", message.c_str());
        }
        else
        {
            active_->abort(result);
            RCLCPP_WARN(get_logger(), "%s", message.c_str());
        }
        active_.reset();
    }

    void advance(const Scan::Goal &goal, double dt)
    {
        // Gazebo 使用连续多圈角度。实车由 serial_comm 在发送前归一化。
        target_.yaw += goal.yaw_speed * dt;
        if (pitch_speed_ == 0.0)
        {
            return;
        }

        // 初始位置可能在指定区间外。按请求速率进入区间，避免一步跳到边界。
        if (target_.pitch <= goal.pitch_min)
        {
            pitch_speed_ = std::abs(pitch_speed_);
        }
        else if (target_.pitch >= goal.pitch_max)
        {
            pitch_speed_ = -std::abs(pitch_speed_);
        }
        const double next = target_.pitch + pitch_speed_ * dt;
        target_.pitch = pitch_speed_ > 0.0 ? std::min<double>(next, goal.pitch_max)
                                           : std::max<double>(next, goal.pitch_min);
    }

    void update()
    {
        if (!active_)
        {
            return;
        }

        // 取消和失联检测不依赖 /clock。即使暂停仿真也能取消。
        if (active_->is_canceling())
        {
            holdIfFresh();
            finish("云台扫描已取消");
            return;
        }

        if (!fresh())
        {
            if (!waiting_)
            {
                finish(jointsFresh() ? "仿真云台控制器反馈中断超过 200 ms"
                                     : "云台关节反馈中断超过 200 ms");
            }
            else if (Clock::now() >= deadline_)
            {
                finish("等待有效云台反馈超时");
            }
            return;
        }

        const auto stamp = now();
        const auto goal = active_->get_goal();
        if (waiting_)
        {
            target_ = measured_;
            pitch_speed_ = goal->pitch_speed;
            last_update_ = stamp;
            elapsed_ = 0.0;
            waiting_ = false;
            RCLCPP_INFO(get_logger(), "开始云台扫描，yaw=%.3f，pitch=%.3f", target_.yaw, target_.pitch);
        }

        const double dt = (stamp - last_update_).seconds();
        last_update_ = stamp;
        if (dt > 0.0 && dt <= 0.1)
        {
            advance(*goal, dt);
            elapsed_ += dt;
        }
        if (!std::isfinite(target_.yaw) || !std::isfinite(target_.pitch) ||
            std::abs(target_.yaw) > std::numeric_limits<float>::max() ||
            target_.pitch < PITCH_MIN || target_.pitch > PITCH_MAX)
        {
            finish("云台扫描目标无效");
            return;
        }
        publishTarget(target_, stamp);

        auto feedback = std::make_shared<Scan::Feedback>();
        feedback->target_yaw = target_.yaw;
        feedback->target_pitch = target_.pitch;
        feedback->current_yaw = measured_.yaw;
        feedback->current_pitch = measured_.pitch;
        feedback->elapsed_time = elapsed_;
        active_->publish_feedback(feedback);
    }

    rclcpp::Subscription<JointState>::SharedPtr state_sub_;
    rclcpp::Subscription<Gimbal>::SharedPtr controller_sub_;
    rclcpp::Publisher<JointState>::SharedPtr command_pub_;
    rclcpp_action::Server<Scan>::SharedPtr server_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::shared_ptr<Handle> active_;
    bool waiting_{false};
    bool controller_ready_{false};
    Clock::time_point deadline_;
    std::optional<Clock::time_point> last_joint_;
    std::optional<Clock::time_point> last_controller_;
    Angles measured_;
    Angles target_;
    double pitch_speed_{0.0};
    rclcpp::Time last_update_;
    double elapsed_{0.0};
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT, request_stop);
    std::signal(SIGTERM, request_stop);

    auto node = std::make_shared<GimbalScanServer>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !stop_requested.test())
    {
        executor.spin_once(10ms);
    }
    node->stop();
    rclcpp::shutdown();
    return 0;
}
