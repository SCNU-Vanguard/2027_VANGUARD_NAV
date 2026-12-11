// Copyright 2025 SMBU PolarBear Team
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

#include "pb_rotate_to_angle/rotate_to_angle_server.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

namespace pb_rotate_to_angle
{
namespace
{
/// Wrap an angle in radians into [-pi, pi).
double wrapRadians(double rad)
{
  double wrapped = std::fmod(rad + M_PI, 2.0 * M_PI);
  if (wrapped < 0.0) wrapped += 2.0 * M_PI;
  return wrapped - M_PI;
}
}  // namespace

RotateToAngleServer::RotateToAngleServer(const rclcpp::NodeOptions & options)
: Node("rotate_to_angle_server", options)
{
  // ---- parameters (all of them live in nav2_params.yaml) ----
  map_frame_ = declare_parameter<std::string>("map_frame", "map");
  base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
  target_topic_ = declare_parameter<std::string>("target_topic", "target_euler");

  kp_ = declare_parameter<double>("kp", 0.8);
  ki_ = declare_parameter<double>("ki", 0.15);
  integral_limit_ = declare_parameter<double>("integral_limit", 0.5);

  max_speed_ = declare_parameter<double>("max_speed", 1.0);
  control_frequency_ = declare_parameter<double>("control_frequency", 50.0);
  tolerance_ = declare_parameter<double>("tolerance", 0.034906585);
  timeout_ = declare_parameter<double>("timeout", 8.0);
  transform_timeout_ = declare_parameter<double>("transform_timeout", 0.05);

  if (control_frequency_ <= 0.0) {
    RCLCPP_WARN(get_logger(), "control_frequency must be > 0, falling back to 50 Hz");
    control_frequency_ = 50.0;
  }
  if (max_speed_ <= 0.0) {
    RCLCPP_WARN(get_logger(), "max_speed must be > 0, falling back to 1 rad/s");
    max_speed_ = 1.0;
  }
  if (timeout_ <= 0.0) {
    RCLCPP_WARN(get_logger(), "timeout must be > 0, falling back to 8 s");
    timeout_ = 8.0;
  }

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  target_pub_ = create_publisher<gimbal_interfaces::msg::HostGimbalTarget>(
    target_topic_, rclcpp::QoS(1));

  action_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  timer_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  action_server_ = rclcpp_action::create_server<RotateToAngle>(
    this, "rotate_to_angle",
    std::bind(&RotateToAngleServer::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&RotateToAngleServer::handleCancel, this, std::placeholders::_1),
    std::bind(&RotateToAngleServer::handleAccepted, this, std::placeholders::_1),
    rcl_action_server_get_default_options(), action_cb_group_);

  timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Duration::from_seconds(1.0 / control_frequency_),
    std::bind(&RotateToAngleServer::controlLoop, this), timer_cb_group_);

  RCLCPP_INFO(
    get_logger(),
    "rotate_to_angle server ready | %s -> %s | target_euler='%s' | kp=%.3f ki=%.3f "
    "max_speed=%.3f rad/s tol=%.4f rad timeout=%.1f s rate=%.1f Hz",
    map_frame_.c_str(), base_frame_.c_str(), target_topic_.c_str(), kp_, ki_, max_speed_,
    tolerance_, timeout_, control_frequency_);
}

// ---------------------------------------------------------------------------
// action callbacks
// ---------------------------------------------------------------------------

rclcpp_action::GoalResponse RotateToAngleServer::handleGoal(
  const rclcpp_action::GoalUUID & /*uuid*/, std::shared_ptr<const RotateToAngle::Goal> goal)
{
  const double target = goal->target_angle_rad;
  if (!std::isfinite(target)) {
    RCLCPP_ERROR(get_logger(), "rejecting goal: target angle is not a finite number");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (std::fabs(target) > 4.0 * M_PI) {
    RCLCPP_WARN(
      get_logger(), "accepting goal with an unusually large target angle (%.3f rad)", target);
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse RotateToAngleServer::handleCancel(
  const std::shared_ptr<GoalHandle> /*goal_handle*/)
{
  // The actual clean-up (stop publishing, set result) happens in the control loop so that
  // everything touching the gimbal command stays in a single place.
  return rclcpp_action::CancelResponse::ACCEPT;
}

void RotateToAngleServer::handleAccepted(const std::shared_ptr<GoalHandle> goal_handle)
{
  // Sanity check the transform *before* taking the lock: if the frames are misconfigured we
  // want to fail fast with a clear message instead of waiting for the timeout in silence.
  double yaw_rad = 0.0;
  if (!lookupYaw(yaw_rad, 1.0)) {
    auto result = std::make_shared<RotateToAngle::Result>();
    result->success = false;
    result->timed_out = false;
    result->target_angle_rad = goal_handle->get_goal()->target_angle_rad;
    result->final_angle_rad = 0.0F;
    result->residual_error_rad = 0.0F;
    result->message =
      "cannot lookup transform '" + map_frame_ + "' -> '" + base_frame_ + "'";
    RCLCPP_ERROR(get_logger(), "%s", result->message.c_str());
    goal_handle->abort(result);
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);

  if (active_goal_ && active_goal_->is_active()) {
    auto result = std::make_shared<RotateToAngle::Result>();
    result->success = false;
    result->timed_out = false;
    result->target_angle_rad = static_cast<float>(target_rad_);
    result->final_angle_rad = static_cast<float>(last_current_rad_);
    result->residual_error_rad = static_cast<float>(last_error_rad_);
    result->message = "preempted by a new goal";
    RCLCPP_WARN(get_logger(), "goal preempted by a new goal");
    active_goal_->abort(result);
  }

  active_goal_ = goal_handle;
  target_rad_ = goal_handle->get_goal()->target_angle_rad;
  integral_ = 0.0;
  accumulated_rad_ = 0.0;
  last_current_rad_ = wrapRadians(-yaw_rad);
  last_error_rad_ = wrapRadians(target_rad_ - last_current_rad_);
  cycle_count_ = 0;
  goal_start_time_ = now();
  last_loop_time_ = goal_start_time_;

  RCLCPP_INFO(
    get_logger(), "new goal: rotate to %.3f rad (current %.3f rad, error %.3f rad)", target_rad_,
    last_current_rad_, last_error_rad_);

  publishCommand(0.0);
  publishFeedback();
}

// ---------------------------------------------------------------------------
// control
// ---------------------------------------------------------------------------

void RotateToAngleServer::controlLoop()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!active_goal_) {
    return;
  }
  if (!active_goal_->is_active()) {
    active_goal_.reset();
    return;
  }

  if (active_goal_->is_canceling()) {
    publishCommand(0.0);
    sendResult(false, false, "canceled by the client");
    return;
  }

  const rclcpp::Time now_time = now();
  const double elapsed = (now_time - goal_start_time_).seconds();

  double yaw_rad = 0.0;
  if (!lookupYaw(yaw_rad, transform_timeout_)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000, "waiting for transform '%s' -> '%s'",
      map_frame_.c_str(), base_frame_.c_str());
    if (elapsed > timeout_) {
      publishCommand(0.0);
      sendResult(false, true, "timeout: transform never became available");
    }
    return;
  }

  // ROS yaw is counter-clockwise positive, the action uses clockwise positive.
  const double current_rad = wrapRadians(-yaw_rad);
  const double error_rad = wrapRadians(target_rad_ - current_rad);
  last_current_rad_ = current_rad;
  last_error_rad_ = error_rad;
  ++cycle_count_;

  if (std::fabs(error_rad) <= tolerance_) {
    publishCommand(0.0);
    RCLCPP_INFO(
      get_logger(), "target reached: %.3f rad (residual %.3f rad, %zu cycles, %.2f s)", current_rad,
      error_rad, cycle_count_, elapsed);
    sendResult(true, false, "target angle reached");
    return;
  }

  if (elapsed > timeout_) {
    publishCommand(0.0);
    RCLCPP_WARN(
      get_logger(), "timeout after %.2f s: %.3f rad away from the target (%.3f rad)", elapsed,
      error_rad, target_rad_);
    sendResult(false, true, "timeout: target angle not reached");
    return;
  }

  double dt = (now_time - last_loop_time_).seconds();
  last_loop_time_ = now_time;
  dt = std::clamp(dt, 0.0, 0.2);
  if (dt <= 1e-6) {
    return;
  }

  // PI on angular error; output is gimbal yaw speed [rad/s].
  double integral = integral_ + error_rad * dt;
  double i_term = ki_ * integral;
  if (integral_limit_ > 0.0) {
    i_term = std::clamp(i_term, -integral_limit_, integral_limit_);
  }

  double speed = kp_ * error_rad + i_term;
  if (std::fabs(speed) > max_speed_) {
    // Conditional integration: do not wind the integrator up while the output is saturated
    // in the direction that keeps pushing the error towards zero.
    if ((speed > 0.0) == (error_rad > 0.0)) {
      integral = integral_;
      i_term = ki_ * integral;
      if (integral_limit_ > 0.0) {
        i_term = std::clamp(i_term, -integral_limit_, integral_limit_);
      }
      speed = kp_ * error_rad + i_term;
    }
    speed = std::clamp(speed, -max_speed_, max_speed_);
  }
  integral_ = integral;

  // The action/controller uses clockwise-positive yaw, while the lower controller expects
  // the opposite yaw_dot sign. Keep the PI command and feedback in the action convention,
  // and invert only at the hardware command boundary.
  publishCommand(-speed);
  accumulated_rad_ += speed * dt;

  publishFeedback();
}

bool RotateToAngleServer::lookupYaw(double & yaw_rad, double timeout_sec)
{
  try {
    const auto tf = tf_buffer_->lookupTransform(
      map_frame_, base_frame_, tf2::TimePointZero, tf2::durationFromSec(timeout_sec));
    yaw_rad = tf2::getYaw(tf.transform.rotation);
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_DEBUG(get_logger(), "transform lookup failed: %s", ex.what());
    return false;
  }
}

void RotateToAngleServer::publishCommand(double yaw_speed_rad_s)
{
  gimbal_interfaces::msg::HostGimbalTarget msg{};
  msg.yaw_dot = static_cast<float>(yaw_speed_rad_s);
  last_commanded_yaw_dot_rad_s_ = msg.yaw_dot;
  target_pub_->publish(msg);
}

void RotateToAngleServer::publishFeedback()
{
  if (!active_goal_ || !active_goal_->is_active()) {
    return;
  }
  auto feedback = std::make_shared<RotateToAngle::Feedback>();
  feedback->current_angle_rad = static_cast<float>(last_current_rad_);
  feedback->target_angle_rad = static_cast<float>(target_rad_);
  feedback->error_rad = static_cast<float>(last_error_rad_);
  feedback->commanded_gimbal_yaw_rad = static_cast<float>(accumulated_rad_);
  feedback->commanded_gimbal_yaw_dot_rad_s =
    static_cast<float>(last_commanded_yaw_dot_rad_s_);
  active_goal_->publish_feedback(feedback);
}

void RotateToAngleServer::sendResult(bool success, bool timed_out, const std::string & message)
{
  if (!active_goal_) {
    return;
  }

  auto result = std::make_shared<RotateToAngle::Result>();
  result->success = success;
  result->timed_out = timed_out;
  result->target_angle_rad = static_cast<float>(target_rad_);
  result->final_angle_rad = static_cast<float>(last_current_rad_);
  result->residual_error_rad = static_cast<float>(last_error_rad_);
  result->message = message;

  if (!success && !timed_out) {
    // Either cancelled by the client or preempted.
    if (active_goal_->is_canceling()) {
      active_goal_->canceled(result);
    } else {
      active_goal_->abort(result);
    }
  } else if (success) {
    active_goal_->succeed(result);
  } else {
    active_goal_->abort(result);
  }

  RCLCPP_INFO(get_logger(), "goal finished: %s (%s)", message.c_str(), success ? "ok" : "failed");
  active_goal_.reset();
}

}  // namespace pb_rotate_to_angle

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(pb_rotate_to_angle::RotateToAngleServer)
