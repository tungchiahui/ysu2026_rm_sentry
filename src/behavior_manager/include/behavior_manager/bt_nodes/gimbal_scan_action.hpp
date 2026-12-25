#pragma once

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include "behavior_manager/action/gimbal_scan.hpp"
#include "behavior_manager/common/remote_action_task.hpp"
#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

class GimbalScanAction : public BT::StatefulActionNode, public RemoteActionTask
{
    using Scan = behavior_manager::action::GimbalScan;
    using Client = rclcpp_action::Client<Scan>;
    using Handle = rclcpp_action::ClientGoalHandle<Scan>;
    using Clock = std::chrono::steady_clock;

    // 入口串行处理 tick 和 ROS 回调。每次发送独立保存状态，回调不捕获叶子的 this。
    struct Task
    {
        Handle::SharedPtr handle;
        std::optional<Clock::time_point> cancel_deadline;
        bool finished{false};
        bool success{false};
    };

public:
    // 连续两个扫描叶子切换时，先等旧任务确认取消。
    struct Context
    {
        Client::SharedPtr client;
        std::shared_ptr<Task> active;
    };

    GimbalScanAction(const std::string &name, const BT::NodeConfig &config,
                     rclcpp::Node::SharedPtr node, std::shared_ptr<Context> context)
        : BT::StatefulActionNode(name, config), logger_(node->get_logger()), context_(context)
    {
        if (!context_->client)
        {
            context_->client = rclcpp_action::create_client<Scan>(node, "gimbal_scan");
        }
    }

    static BT::PortsList providedPorts()
    {
        const Scan::Goal defaults;
        return {
            BT::InputPort<float>("yaw_speed", "Yaw 扫描角速度，rad/s"),
            BT::InputPort<float>("pitch_speed", defaults.pitch_speed, "Pitch 初始角速度，rad/s"),
            BT::InputPort<float>("pitch_min", defaults.pitch_min, "Pitch 下限，rad"),
            BT::InputPort<float>("pitch_max", defaults.pitch_max, "Pitch 上限，rad")
        };
    }

    bool waitForServer(std::chrono::seconds timeout) override
    {
        return context_->client->wait_for_action_server(timeout);
    }

    bool isTaskFinished() const override
    {
        return !context_->active || context_->active->finished;
    }

private:
    static void cancel(Client::SharedPtr client, Handle::SharedPtr handle, rclcpp::Logger logger)
    {
        try
        {
            client->async_cancel_goal(handle);
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(logger, "发送云台取消请求失败：%s", e.what());
        }
    }

    BT::NodeStatus onStart() override
    {
        task_.reset();
        const auto yaw = getInput<float>("yaw_speed");
        const auto pitch = getInput<float>("pitch_speed");
        const auto min = getInput<float>("pitch_min");
        const auto max = getInput<float>("pitch_max");
        if (!yaw || !pitch || !min || !max || !std::isfinite(yaw.value()) ||
            !std::isfinite(pitch.value()) || !std::isfinite(min.value()) ||
            !std::isfinite(max.value()) || min.value() >= max.value())
        {
            RCLCPP_ERROR(logger_, "云台扫描参数缺失或无效");
            return BT::NodeStatus::FAILURE;
        }
        goal_.yaw_speed = yaw.value();
        goal_.pitch_speed = pitch.value();
        goal_.pitch_min = min.value();
        goal_.pitch_max = max.value();
        return sendWhenReady();
    }

    BT::NodeStatus sendWhenReady()
    {
        if (!isTaskFinished())
        {
            const auto &deadline = context_->active->cancel_deadline;
            if (deadline && Clock::now() < *deadline)
            {
                return BT::NodeStatus::RUNNING;
            }
            RCLCPP_ERROR(logger_, "已有云台任务运行或上次取消超时");
            return BT::NodeStatus::FAILURE;
        }

        auto client = context_->client;
        if (!client->action_server_is_ready())
        {
            RCLCPP_ERROR(logger_, "未找到云台扫描服务");
            return BT::NodeStatus::FAILURE;
        }
        task_ = std::make_shared<Task>();
        context_->active = task_;
        Client::SendGoalOptions options;
        options.goal_response_callback =
            [task = task_, weak = Client::WeakPtr(client), logger = logger_](Handle::SharedPtr handle)
            {
                if (!handle)
                {
                    task->finished = true;
                    RCLCPP_WARN(logger, "云台扫描目标被拒绝");
                    return;
                }
                task->handle = handle;
                // Parallel 可能在目标答复前就已停止本叶子。
                if (task->cancel_deadline)
                {
                    if (auto client = weak.lock())
                    {
                        cancel(client, handle, logger);
                    }
                }
            };
        options.result_callback =
            [weak = std::weak_ptr<Task>(task_), logger = logger_](const Handle::WrappedResult &result)
            {
                if (auto task = weak.lock())
                {
                    task->finished = true;
                    task->success = result.code == rclcpp_action::ResultCode::SUCCEEDED &&
                                    result.result && result.result->success;
                    RCLCPP_INFO(logger, "云台扫描结束，状态码=%d，%s", static_cast<int>(result.code),
                                result.result ? result.result->message.c_str() : "无结果");
                }
            };
        try
        {
            client->async_send_goal(goal_, options);
        }
        catch (const std::exception &e)
        {
            task_->finished = true;
            RCLCPP_ERROR(logger_, "发送云台扫描目标失败：%s", e.what());
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
        if (!task_)
        {
            return sendWhenReady();
        }
        if (!task_->finished)
        {
            return BT::NodeStatus::RUNNING;
        }
        return task_->success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }

    void onHalted() override
    {
        if (task_ && !task_->finished && !task_->cancel_deadline)
        {
            task_->cancel_deadline = Clock::now() + std::chrono::seconds(3);
            if (task_->handle)
            {
                cancel(context_->client, task_->handle, logger_);
            }
        }
    }

    rclcpp::Logger logger_;
    std::shared_ptr<Context> context_;
    std::shared_ptr<Task> task_;
    Scan::Goal goal_;
};
