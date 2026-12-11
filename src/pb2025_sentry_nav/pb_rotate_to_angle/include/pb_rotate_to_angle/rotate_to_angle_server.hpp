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

#ifndef PB_ROTATE_TO_ANGLE__ROTATE_TO_ANGLE_SERVER_HPP_
#define PB_ROTATE_TO_ANGLE__ROTATE_TO_ANGLE_SERVER_HPP_

#include <cstddef>
#include <memory>
#include <mutex>
#include <string>

#include "pb_rotate_to_angle/action/rotate_to_angle.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "gimbal_interfaces/msg/host_gimbal_target.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace pb_rotate_to_angle
{

/** Absolute-yaw action server with a PI controller whose output is gimbal yaw speed (rad/s). */
class RotateToAngleServer : public rclcpp::Node
{
public:
  using RotateToAngle = pb_rotate_to_angle::action::RotateToAngle;
  using GoalHandle = rclcpp_action::ServerGoalHandle<RotateToAngle>;

  explicit RotateToAngleServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // ---- action callbacks ---------------------------------------------------
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const RotateToAngle::Goal> goal);
  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandle> goal_handle);
  void handleAccepted(const std::shared_ptr<GoalHandle> goal_handle);

  // ---- control ------------------------------------------------------------
  void controlLoop();
  bool lookupYaw(double & yaw_rad, double timeout_sec);
  void publishCommand(double yaw_speed_rad_s);
  void publishFeedback();
  void sendResult(bool success, bool timed_out, const std::string & message);

  // ---- parameters ---------------------------------------------------------
  std::string map_frame_;
  std::string base_frame_;
  std::string target_topic_;
  double kp_{0.8};
  double ki_{0.15};
  double integral_limit_{10.0};
  double max_speed_{1.0};
  double control_frequency_{50.0};
  double tolerance_{0.034906585};
  double timeout_{8.0};
  double transform_timeout_{0.05};

  // ---- ROS interfaces -----------------------------------------------------
  rclcpp_action::Server<RotateToAngle>::SharedPtr action_server_;
  rclcpp::Publisher<gimbal_interfaces::msg::HostGimbalTarget>::SharedPtr target_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::CallbackGroup::SharedPtr action_cb_group_;
  rclcpp::CallbackGroup::SharedPtr timer_cb_group_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // ---- runtime state (guarded by mutex_) ----------------------------------
  std::mutex mutex_;
  std::shared_ptr<GoalHandle> active_goal_;
  double target_rad_{0.0};
  double integral_{0.0};
  double accumulated_rad_{0.0};
  double last_commanded_yaw_dot_rad_s_{0.0};
  double last_current_rad_{0.0};
  double last_error_rad_{0.0};
  std::size_t cycle_count_{0};
  rclcpp::Time goal_start_time_;
  rclcpp::Time last_loop_time_;
};

}  // namespace pb_rotate_to_angle

#endif  // PB_ROTATE_TO_ANGLE__ROTATE_TO_ANGLE_SERVER_HPP_
