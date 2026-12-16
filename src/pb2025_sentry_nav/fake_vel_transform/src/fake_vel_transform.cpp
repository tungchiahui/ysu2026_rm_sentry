// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "fake_vel_transform/fake_vel_transform.hpp"

#include <algorithm>
#include <cmath>

#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace fake_vel_transform
{

constexpr double EPSILON = 1e-5;
constexpr double CONTROLLER_TIMEOUT = 0.5;
constexpr auto COMMAND_TIMEOUT = std::chrono::milliseconds(200);
constexpr auto SIM_CLOCK_TIMEOUT = std::chrono::milliseconds(500);
constexpr double MAX_ANGULAR_SPEED = 3.0;

FakeVelTransform::FakeVelTransform(const rclcpp::NodeOptions & options)
: Node("fake_vel_transform", options)
{
  RCLCPP_INFO(get_logger(), "Start FakeVelTransform!");

  this->declare_parameter<std::string>("robot_base_frame", "gimbal_link");
  this->declare_parameter<std::string>("fake_robot_base_frame", "gimbal_link_fake");
  this->declare_parameter<std::string>("odom_topic", "odom");
  this->declare_parameter<std::string>("local_plan_topic", "local_plan");
  this->declare_parameter<std::string>("cmd_spin_topic", "cmd_spin");
  this->declare_parameter<std::string>("input_cmd_vel_topic", "");
  this->declare_parameter<std::string>("output_cmd_vel_topic", "");
  this->declare_parameter<float>("init_spin_speed", 0.0);

  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("fake_robot_base_frame", fake_robot_base_frame_);
  this->get_parameter("odom_topic", odom_topic_);
  this->get_parameter("local_plan_topic", local_plan_topic_);
  this->get_parameter("cmd_spin_topic", cmd_spin_topic_);
  this->get_parameter("input_cmd_vel_topic", input_cmd_vel_topic_);
  this->get_parameter("output_cmd_vel_topic", output_cmd_vel_topic_);
  this->get_parameter("init_spin_speed", spin_speed_);

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  cmd_vel_chassis_pub_ =
    this->create_publisher<geometry_msgs::msg::Twist>(output_cmd_vel_topic_, 1);

  cmd_spin_sub_ = this->create_subscription<example_interfaces::msg::Float32>(
    cmd_spin_topic_, 1, std::bind(&FakeVelTransform::cmdSpinCallback, this, std::placeholders::_1));
  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    input_cmd_vel_topic_, 10,
    std::bind(&FakeVelTransform::cmdVelCallback, this, std::placeholders::_1));

  odom_sub_filter_.subscribe(this, odom_topic_);
  local_plan_sub_filter_.subscribe(this, local_plan_topic_);
  odom_sub_filter_.registerCallback(
    std::bind(&FakeVelTransform::odometryCallback, this, std::placeholders::_1));
  local_plan_sub_filter_.registerCallback(
    std::bind(&FakeVelTransform::localPlanCallback, this, std::placeholders::_1));

  // In Navigation2 Humble release, the velocity is published by the controller without timestamped.
  // We consider the velocity is published at the same time as local_plan.
  // Therefore, we use ApproximateTime policy to synchronize `cmd_vel` and `odometry`.
  sync_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(
    SyncPolicy(100), odom_sub_filter_, local_plan_sub_filter_);
  sync_->registerCallback(
    std::bind(&FakeVelTransform::syncCallback, this, std::placeholders::_1, std::placeholders::_2));

  // 50Hz Timer to send transform from `robot_base_frame` to `fake_robot_base_frame`
  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(20), std::bind(&FakeVelTransform::publishTransform, this));
  velocity_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(20), std::bind(&FakeVelTransform::publishVelocity, this));
}

void FakeVelTransform::cmdSpinCallback(const example_interfaces::msg::Float32::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  spin_speed_ = std::isfinite(msg->data) ? msg->data : 0.0f;
  spin_expiry_ = Clock::now() + COMMAND_TIMEOUT;
}

void FakeVelTransform::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
{
  // NOTE: Haven't synced with local_plan
  if ((rclcpp::Clock().now() - last_controller_activate_time_).seconds() > CONTROLLER_TIMEOUT) {
    current_robot_base_angle_ = tf2::getYaw(msg->pose.pose.orientation);
  }
}

// Called with cmd_vel_mutex_ held. Only navigation follows the simulation clock.
FakeVelTransform::NavTime FakeVelTransform::navigationTime(Clock::time_point wall_now)
{
  const bool sim = get_clock()->ros_time_is_active();
  const auto now = sim ? NavTime(this->now().nanoseconds())
                       : std::chrono::duration_cast<NavTime>(wall_now.time_since_epoch());
  const bool stalled = sim && wall_now - last_clock_update_ >= SIM_CLOCK_TIMEOUT;
  if (sim != using_sim_time_ || now < last_nav_time_ || stalled) {
    // Do not replay pending or transformed motion across clock resets or pauses.
    latest_cmd_vel_.reset();
    nav_expiry_ = {};
  }
  if (sim != using_sim_time_ || now != last_nav_time_) {
    last_clock_update_ = wall_now;
    last_nav_time_ = now;
    using_sim_time_ = sim;
  } else if (stalled) {
    return NavTime::zero();
  }
  return now;
}

void FakeVelTransform::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  const auto now = navigationTime(Clock::now());
  const bool is_zero_vel = std::abs(msg->linear.x) < EPSILON && std::abs(msg->linear.y) < EPSILON &&
                           std::abs(msg->angular.z) < EPSILON;
  if (
    now == NavTime::zero() || is_zero_vel || !std::isfinite(msg->linear.x) ||
    !std::isfinite(msg->linear.y) || !std::isfinite(msg->angular.z)) {
    // A delayed sync must not restore motion after a stop.
    latest_cmd_vel_.reset();
    nav_velocity_ = geometry_msgs::msg::Twist{};
    nav_expiry_ = {};
    return;
  }

  const auto expiry = now + COMMAND_TIMEOUT;
  if ((rclcpp::Clock().now() - last_controller_activate_time_).seconds() > CONTROLLER_TIMEOUT) {
    latest_cmd_vel_.reset();
    nav_velocity_ = transformVelocity(msg, current_robot_base_angle_);
    nav_expiry_ = expiry;
  } else {
    latest_cmd_vel_ = msg;
    pending_nav_expiry_ = expiry;
  }
}

void FakeVelTransform::localPlanCallback(const nav_msgs::msg::Path::ConstSharedPtr & /*msg*/)
{
  // Consider nav2_controller_server is activated when receiving local_plan
  last_controller_activate_time_ = rclcpp::Clock().now();
}

void FakeVelTransform::syncCallback(
  const nav_msgs::msg::Odometry::ConstSharedPtr & odom_msg,
  const nav_msgs::msg::Path::ConstSharedPtr & /*local_plan_msg*/)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  current_robot_base_angle_ = tf2::getYaw(odom_msg->pose.pose.orientation);
  if (!latest_cmd_vel_) {
    return;
  }

  // Keep the original command deadline, even if synchronization was delayed.
  nav_velocity_ = transformVelocity(latest_cmd_vel_, current_robot_base_angle_);
  nav_expiry_ = pending_nav_expiry_;
  latest_cmd_vel_.reset();
}

void FakeVelTransform::publishVelocity()
{
  geometry_msgs::msg::Twist velocity;
  {
    std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
    const auto now = Clock::now();
    const auto nav_now = navigationTime(now);
    const bool nav_valid = nav_now < nav_expiry_ && std::isfinite(nav_velocity_.linear.x) &&
                           std::isfinite(nav_velocity_.linear.y);
    if (nav_valid) {
      velocity = nav_velocity_;
    }
    // Preserve init_spin_speed for navigation only until the first explicit spin command.
    const bool use_initial_spin = nav_valid && spin_expiry_ == Clock::time_point{};
    if ((now < spin_expiry_ || use_initial_spin) && std::isfinite(spin_speed_)) {
      velocity.angular.z += spin_speed_;
    }
  }

  velocity.angular.z =
    std::max(-MAX_ANGULAR_SPEED, std::min(MAX_ANGULAR_SPEED, velocity.angular.z));
  cmd_vel_chassis_pub_->publish(velocity);
}

void FakeVelTransform::publishTransform()
{
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = this->get_clock()->now();
  t.header.frame_id = robot_base_frame_;
  t.child_frame_id = fake_robot_base_frame_;
  tf2::Quaternion q;
  q.setRPY(0, 0, -current_robot_base_angle_);
  t.transform.rotation = tf2::toMsg(q);
  tf_broadcaster_->sendTransform(t);
}

geometry_msgs::msg::Twist FakeVelTransform::transformVelocity(
  const geometry_msgs::msg::Twist::SharedPtr & twist, float yaw_diff)
{
  geometry_msgs::msg::Twist aft_tf_vel;
  aft_tf_vel.angular.z = twist->angular.z;
  aft_tf_vel.linear.x = twist->linear.x * cos(yaw_diff) + twist->linear.y * sin(yaw_diff);
  aft_tf_vel.linear.y = -twist->linear.x * sin(yaw_diff) + twist->linear.y * cos(yaw_diff);
  return aft_tf_vel;
}

}  // namespace fake_vel_transform

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(fake_vel_transform::FakeVelTransform)
