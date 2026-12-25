#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include "behaviortree_cpp/action_node.h"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "behavior_manager/common/remote_action_task.hpp"

// 上层行为树只下发目标位姿，路径规划、跟踪和恢复交给 Nav2 的默认行为树。
class NavigateToPoseAction : public BT::StatefulActionNode, public RemoteActionTask
{
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using Client = rclcpp_action::Client<NavigateToPose>;
    using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    // 每次发送单独保存状态。入口在同一线程中依次处理 ROS 回调和 BT tick。
    struct GoalState
    {
        GoalHandle::SharedPtr handle;
        NavigateToPose::Feedback::ConstSharedPtr feedback;
        // 仅在 BT 要求取消后设置，正常导航不限时。
        std::optional<std::chrono::steady_clock::time_point> cancel_deadline;
        bool finished{false};
        rclcpp_action::ResultCode result_code{rclcpp_action::ResultCode::UNKNOWN};
    };

public:
    // 同一棵树的导航叶子共用一个客户端，切换点位时等旧目标结束再发新目标。
    struct NavigationContext
    {
        Client::SharedPtr client;
        std::shared_ptr<GoalState> active_goal;
    };

    NavigateToPoseAction(
        const std::string &name,
        const BT::NodeConfig &config,
        rclcpp::Node::SharedPtr node,
        std::shared_ptr<NavigationContext> navigation)
        : BT::StatefulActionNode(name, config),
        node_(node),
        navigation_(navigation)
    {
        if (!navigation_->client)
        {
            // 使用相对名称，跟随实车或仿真的 namespace。
            navigation_->client = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");
        }
    }

    static BT::PortsList providedPorts()
    {
        return {
            BT::InputPort<double>("x", "目标 X 坐标，单位 m"),
            BT::InputPort<double>("y", "目标 Y 坐标，单位 m"),
            BT::InputPort<double>("yaw", 0.0, "目标朝向，单位 rad"),
            BT::InputPort<std::string>("frame_id", "map", "目标坐标系"),
            BT::OutputPort<float>("distance_remaining", "剩余导航距离，单位 m"),
            BT::OutputPort<double>("navigation_time", "已导航时间，单位 s"),
            BT::OutputPort<int16_t>("number_of_recoveries", "恢复行为次数")
        };
    }

    bool waitForServer(std::chrono::seconds timeout) override
    {
        return navigation_->client->wait_for_action_server(timeout);
    }

    bool isTaskFinished() const override
    {
        return !navigation_->active_goal || navigation_->active_goal->finished;
    }

private:
    // 只取消本次目标。取消请求的答复不代表导航已经结束，仍需等待结果回调。
    static void request_cancel(
        Client::SharedPtr client,
        GoalHandle::SharedPtr handle,
        rclcpp::Logger logger)
    {
        try
        {
            client->async_cancel_goal(handle);
            RCLCPP_INFO(logger, "已发送导航任务取消请求");
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(logger, "发送导航取消请求失败：%s", e.what());
        }
    }

    BT::NodeStatus onStart() override
    {
        const auto x = getInput<double>("x");
        const auto y = getInput<double>("y");
        const auto yaw = getInput<double>("yaw");
        const auto frame_id = getInput<std::string>("frame_id");

        if (!x || !y || !yaw || !frame_id || frame_id.value().empty()
            || !std::isfinite(x.value()) || !std::isfinite(y.value()) || !std::isfinite(yaw.value()))
        {
            RCLCPP_ERROR(node_->get_logger(), "导航目标参数缺失或数值无效");
            return BT::NodeStatus::FAILURE;
        }

        goal_.pose.header.frame_id = frame_id.value();
        goal_.pose.pose.position.x = x.value();
        goal_.pose.pose.position.y = y.value();
        goal_.pose.pose.orientation.z = std::sin(yaw.value() / 2.0);
        goal_.pose.pose.orientation.w = std::cos(yaw.value() / 2.0);

        // 旧目标仍由 navigation_ 持有。同一叶子重新进入时也不能丢掉旧任务的收尾状态。
        state_.reset();
        return trySendGoal();
    }

    BT::NodeStatus trySendGoal()
    {
        if (!isTaskFinished())
        {
            // 与入口收尾一样，取消最多等待 3s。超时后保留旧任务，不能贸然下发新目标。
            const auto &deadline = navigation_->active_goal->cancel_deadline;
            if (deadline && std::chrono::steady_clock::now() >= *deadline)
            {
                RCLCPP_ERROR(node_->get_logger(), "等待上一次导航取消超时，未发送新目标");
                return BT::NodeStatus::FAILURE;
            }

            return BT::NodeStatus::RUNNING;
        }

        if (!navigation_->client->action_server_is_ready())
        {
            RCLCPP_WARN(node_->get_logger(), "尚未发现导航 Action 服务");
            return BT::NodeStatus::FAILURE;
        }

        goal_.pose.header.stamp = node_->now();
        state_ = std::make_shared<GoalState>();
        navigation_->active_goal = state_;

        Client::SendGoalOptions options;
        auto logger = node_->get_logger();

        options.goal_response_callback =
            [state = state_, client = Client::WeakPtr(navigation_->client), logger](GoalHandle::SharedPtr handle)
            {
                if (!handle)
                {
                    state->finished = true;
                    RCLCPP_WARN(logger, "导航目标被拒绝");
                    return;
                }

                state->handle = handle;
                RCLCPP_INFO(logger, "导航目标已被接受");

                // 目标答复晚于 halt，此时 BT 可能已经不再 tick 这个叶子。
                if (state->cancel_deadline)
                {
                    if (auto action_client = client.lock())
                    {
                        request_cancel(action_client, handle, logger);
                    }
                }
            };

        // 句柄持有以下两个回调，使用弱引用避免与 GoalState 循环持有。
        std::weak_ptr<GoalState> weak_state = state_;
        options.feedback_callback =
            [weak_state](GoalHandle::SharedPtr, NavigateToPose::Feedback::ConstSharedPtr feedback)
            {
                if (auto state = weak_state.lock())
                {
                    state->feedback = feedback;
                }
            };

        options.result_callback =
            [weak_state, logger](const GoalHandle::WrappedResult &result)
            {
                if (auto state = weak_state.lock())
                {
                    state->result_code = result.code;
                    state->finished = true;
                    RCLCPP_INFO(logger, "导航任务已结束，结果状态码=%d", static_cast<int>(result.code));
                }
            };

        try
        {
            navigation_->client->async_send_goal(goal_, options);
        }
        catch (const std::exception &e)
        {
            state_->finished = true;
            RCLCPP_ERROR(logger, "发送导航目标失败：%s", e.what());
            return BT::NodeStatus::FAILURE;
        }

        RCLCPP_INFO(logger, "已发送导航目标：%s (%.2f, %.2f)，等待服务端答复",
            goal_.pose.header.frame_id.c_str(), goal_.pose.pose.position.x, goal_.pose.pose.position.y);

        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
        // state_ 为空说明还在等上一个目标收尾，发送后不再重复下发。
        if (!state_)
        {
            return trySendGoal();
        }

        // 只在 tick 时更新已绑定的黑板端口，旧任务晚到的反馈不会覆盖新任务。
        if (const auto &feedback = state_->feedback)
        {
            if (config().output_ports.count("distance_remaining"))
            {
                setOutput("distance_remaining", feedback->distance_remaining);
            }
            if (config().output_ports.count("navigation_time"))
            {
                setOutput("navigation_time", rclcpp::Duration(feedback->navigation_time).seconds());
            }
            if (config().output_ports.count("number_of_recoveries"))
            {
                setOutput("number_of_recoveries", feedback->number_of_recoveries);
            }
            state_->feedback.reset();
        }

        if (!state_->finished)
        {
            return BT::NodeStatus::RUNNING;
        }

        // Humble 的 NavigateToPose 没有业务 success 字段，拒绝、中止和外部取消均失败。
        return state_->result_code == rclcpp_action::ResultCode::SUCCEEDED
            ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }

    void onHalted() override
    {
        if (!state_ || state_->finished || state_->cancel_deadline)
        {
            return;
        }

        state_->cancel_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        if (state_->handle)
        {
            request_cancel(navigation_->client, state_->handle, node_->get_logger());
        }
    }

    rclcpp::Node::SharedPtr node_;
    std::shared_ptr<NavigationContext> navigation_;
    NavigateToPose::Goal goal_;
    std::shared_ptr<GoalState> state_;
};
