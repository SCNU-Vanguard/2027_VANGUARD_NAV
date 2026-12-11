// waypoint_mission_sender —— 把硬编码的目标点整批发给 nav2 的 waypoint_follower。
//
// 数据流：
//   本节点 --(nav2_msgs/action/FollowWaypoints)--> waypoint_follower --(NavigateToPose)--> bt_navigator
//
// 一个 FollowWaypoints 目标里可以带任意多个点，waypoint_follower 会按顺序逐个导航：
//   到达 → 执行 waypoint_task_executor_plugin（本工程配的是 WaitAtWaypoint，
//   停 200 ms）→ 下一个。所以“发一串点”只需要一次 send_goal，不需要自己写循环。
//
// 用法（仿真，机器人在 red_standard_robot1 命名空间下）：
//   ros2 run waypoint_mission_sender waypoint_mission_sender --ros-args -r __ns:=/red_standard_robot1
// 或者直接：
//   ros2 launch waypoint_mission_sender waypoint_mission.launch.py namespace:=red_standard_robot1

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/follow_waypoints.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace waypoint_mission_sender
{

using FollowWaypoints = nav2_msgs::action::FollowWaypoints;
using GoalHandle = rclcpp_action::ClientGoalHandle<FollowWaypoints>;

// ---------------------------------------------------------------------------
// 1. 目标点就写在这里（改这里即可，不用动其它代码）
//    x / y  : 米，坐标系是 nav2 的 global_frame（本工程 = map）
//    yaw_deg: 度，机头朝向；0 = map 的 +x 方向，逆时针为正
//    note   : 只是日志里的说明文字，随便写
// ---------------------------------------------------------------------------
struct WaypointSpec
{
  double x;
  double y;
  double yaw_deg;
  const char * note;
};

// 注：这些点按 rmuc_2025 仿真地图挑的（都落在离墙 >0.4 m 的空地上，可从西侧走到东南角）。
//     换地图 / 上实车前请按实际场地改坐标，否则目标点可能落在障碍物里，
//     表现是 waypoint_follower 一直报 "Failed to plan" 或者点被算作 missed。
static const std::vector<WaypointSpec> kWaypoints = {
  {-1.88, 2.072, 0.0, "西北开阔区"},
};

class WaypointMissionSender : public rclcpp::Node
{
public:
  WaypointMissionSender()
  : Node("waypoint_mission_sender")
  {
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    server_timeout_ = declare_parameter<double>("server_timeout", 30.0);
    send_delay_ = declare_parameter<double>("send_delay", 1.0);
    max_retries_ = declare_parameter<int>("max_retries", 1);
    retry_delay_ = declare_parameter<double>("retry_delay", 2.0);
    max_rejected_attempts_ = declare_parameter<int>("max_rejected_attempts", 10);
    rejected_retry_delay_ = declare_parameter<double>("rejected_retry_delay", 1.0);

    client_ = rclcpp_action::create_client<FollowWaypoints>(this, "follow_waypoints");

    // 把整条任务路径也发出来，方便在 RViz 里（Path 显示项）先看一眼要走的点。
    path_pub_ = create_publisher<nav_msgs::msg::Path>(
      "mission_path", rclcpp::QoS(1).transient_local());
  }

  // 返回 true 表示所有点都到达了。
  bool run()
  {
    if (kWaypoints.empty()) {
      RCLCPP_ERROR(get_logger(), "kWaypoints 是空的，没有可发送的目标点。");
      return false;
    }

    logWaypoints();
    publishPath();

    if (send_delay_ > 0.0) {
      RCLCPP_INFO(get_logger(), "%.1f s 后发送任务（给 nav2 一点准备时间）…", send_delay_);
      std::this_thread::sleep_for(std::chrono::duration<double>(send_delay_));
    }

    RCLCPP_INFO(
      get_logger(), "等待动作服务器 follow_waypoints（最多 %.1f s）…", server_timeout_);
    if (!client_->wait_for_action_server(std::chrono::duration<double>(server_timeout_))) {
      RCLCPP_ERROR(get_logger(), "等不到 follow_waypoints 动作服务器。逐项排查：");
      RCLCPP_ERROR(
        get_logger(), "  1) nav2 有没有起来：ros2 node list | grep waypoint_follower");
      RCLCPP_ERROR(
        get_logger(), "  2) 命名空间对不对：ros2 action list | grep follow_waypoints"
        "（仿真默认 /red_standard_robot1/follow_waypoints）");
      RCLCPP_ERROR(
        get_logger(), "  3) 节点生命周期是否 active：ros2 lifecycle get "
        "/<ns>/waypoint_follower");
      return false;
    }
    RCLCPP_INFO(get_logger(), "动作服务器已就绪，开始执行任务。");

    // pending 里存“还没到达的点”在 kWaypoints 里的下标，重试时只重发这些。
    std::vector<size_t> pending;
    pending.reserve(kWaypoints.size());
    for (size_t i = 0; i < kWaypoints.size(); ++i) {
      pending.push_back(i);
    }

    int round = 0;
    while (!pending.empty()) {
      RCLCPP_INFO(
        get_logger(), "—— 第 %d 轮：发送 %zu 个目标点 ——", ++round, pending.size());

      std::vector<size_t> missed;
      if (!sendAndWait(pending, missed)) {
        return false;  // 目标被反复拒绝 / 结果异常，已经打日志了
      }

      if (missed.empty()) {
        pending.clear();
        break;
      }

      std::ostringstream oss;
      for (size_t i = 0; i < missed.size(); ++i) {
        const auto & wp = kWaypoints[missed[i]];
        oss << (i ? ", " : "") << "#" << missed[i] << "(" << wp.x << ", " << wp.y << ")";
      }
      RCLCPP_WARN(get_logger(), "%zu 个点没到达：%s", missed.size(), oss.str().c_str());

      if (round > max_retries_) {
        RCLCPP_ERROR(get_logger(), "重试次数已用尽（max_retries=%d），放弃。", max_retries_);
        break;
      }

      RCLCPP_WARN(
        get_logger(), "%.1f s 后只重发这些没到的点…", retry_delay_);
      std::this_thread::sleep_for(std::chrono::duration<double>(retry_delay_));
      pending = missed;
    }

    const bool ok = pending.empty();
    if (ok) {
      RCLCPP_INFO(
        get_logger(), "任务完成：%zu 个目标点全部到达。", kWaypoints.size());
    } else {
      RCLCPP_ERROR(get_logger(), "任务失败：仍有 %zu 个点没到达。", pending.size());
    }
    return ok;
  }

private:
  void logWaypoints() const
  {
    RCLCPP_INFO(
      get_logger(), "任务共 %zu 个目标点，坐标系 %s：",
      kWaypoints.size(), frame_id_.c_str());
    for (size_t i = 0; i < kWaypoints.size(); ++i) {
      const auto & wp = kWaypoints[i];
      RCLCPP_INFO(
        get_logger(), "  #%zu  x=%6.2f  y=%6.2f  yaw=%6.1f°  // %s",
        i, wp.x, wp.y, wp.yaw_deg, wp.note);
    }
  }

  geometry_msgs::msg::PoseStamped makePose(const WaypointSpec & wp) const
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = frame_id_;
    pose.header.stamp = now();
    pose.pose.position.x = wp.x;
    pose.pose.position.y = wp.y;
    pose.pose.position.z = 0.0;

    // 只绕 z 轴转，直接用半角公式算四元数，省掉 tf2 依赖。
    const double yaw = wp.yaw_deg * M_PI / 180.0;
    pose.pose.orientation.x = 0.0;
    pose.pose.orientation.y = 0.0;
    pose.pose.orientation.z = std::sin(yaw * 0.5);
    pose.pose.orientation.w = std::cos(yaw * 0.5);
    return pose;
  }

  void publishPath()
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = frame_id_;
    path.header.stamp = now();
    for (const auto & wp : kWaypoints) {
      path.poses.push_back(makePose(wp));
    }
    path_pub_->publish(path);
    RCLCPP_INFO(
      get_logger(), "已发布 mission_path（%zu 个位姿），可在 RViz 里加 Path 显示。",
      path.poses.size());
  }

  // 发一轮 goal 并等结果；missed 返回这一轮里没到达的点的 kWaypoints 下标。
  // 返回 false 表示没救的错误（点被反复拒绝、结果拿不到）。
  bool sendAndWait(const std::vector<size_t> & idxs, std::vector<size_t> & missed)
  {
    FollowWaypoints::Goal goal;
    goal.poses.reserve(idxs.size());
    for (size_t idx : idxs) {
      goal.poses.push_back(makePose(kWaypoints[idx]));
    }

    last_feedback_index_ = -1;
    auto options = rclcpp_action::Client<FollowWaypoints>::SendGoalOptions();
    options.feedback_callback =
      [this, idxs](
      GoalHandle::SharedPtr,
      const std::shared_ptr<const FollowWaypoints::Feedback> feedback) {
        const auto cur = static_cast<int>(feedback->current_waypoint);
        if (cur == last_feedback_index_ || cur < 0) {
          return;
        }
        last_feedback_index_ = cur;
        if (static_cast<size_t>(cur) < idxs.size()) {
          const size_t wp_idx = idxs[cur];
          const auto & wp = kWaypoints[wp_idx];
          RCLCPP_INFO(
            get_logger(), "正在前往第 %d/%zu 个点 → #%zu (%.2f, %.2f) %s",
            cur + 1, idxs.size(), wp_idx, wp.x, wp.y, wp.note);
        }
      };

    // nav2 刚起来时 waypoint_follower 可能还没激活，goal 会被直接拒（handle 为空）。
    // 这里重试几次，把“起来慢”和“配错了”区分开。
    GoalHandle::SharedPtr handle;
    for (int attempt = 0; attempt <= max_rejected_attempts_; ++attempt) {
      auto goal_future = client_->async_send_goal(goal, options);
      if (rclcpp::spin_until_future_complete(
          shared_from_this(), goal_future, std::chrono::seconds(10)) !=
        rclcpp::FutureReturnCode::SUCCESS)
      {
        RCLCPP_ERROR(get_logger(), "发送 goal 后 10 s 没收到响应。");
        return false;
      }
      handle = goal_future.get();
      if (handle) {
        break;
      }
      RCLCPP_WARN(
        get_logger(), "goal 被拒绝（第 %d 次）。waypoint_follower 大概率还没切到 active，"
        "%.1f s 后重试…", attempt + 1, rejected_retry_delay_);
      std::this_thread::sleep_for(std::chrono::duration<double>(rejected_retry_delay_));
    }

    if (!handle) {
      RCLCPP_ERROR(
        get_logger(), "goal 连续被拒绝，放弃。检查 waypoint_follower 是否 active、"
        "参数里 frame_id（%s）是否存在。", frame_id_.c_str());
      return false;
    }

    RCLCPP_INFO(get_logger(), "goal 已被接受，等待执行结果…");
    auto result_future = client_->async_get_result(handle);
    if (rclcpp::spin_until_future_complete(shared_from_this(), result_future) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      RCLCPP_ERROR(get_logger(), "等结果时被中断（Ctrl-C？）。");
      return false;
    }

    const auto wrapped = result_future.get();
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_ERROR(
        get_logger(), "任务以非成功状态结束（code=%d，1=成功 2=取消 3=中止 4=未知）。",
        static_cast<int>(wrapped.code));
      if (wrapped.code == rclcpp_action::ResultCode::CANCELED) {
        return false;
      }
      // 中止/未知时 result 里仍可能带 missed 列表，交给上层判断
      if (!wrapped.result) {
        return false;
      }
    }

    if (wrapped.result) {
      for (const auto missed_idx : wrapped.result->missed_waypoints) {
        if (missed_idx >= 0 && static_cast<size_t>(missed_idx) < idxs.size()) {
          missed.push_back(idxs[missed_idx]);
        }
      }
    }
    std::sort(missed.begin(), missed.end());
    return true;
  }

  std::string frame_id_;
  double server_timeout_{30.0};
  double send_delay_{1.0};
  int max_retries_{1};
  double retry_delay_{2.0};
  int max_rejected_attempts_{10};
  double rejected_retry_delay_{1.0};
  int last_feedback_index_{-1};

  rclcpp_action::Client<FollowWaypoints>::SharedPtr client_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
};

}  // namespace waypoint_mission_sender

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  bool ok = false;
  {
    auto node = std::make_shared<waypoint_mission_sender::WaypointMissionSender>();
    ok = node->run();
  }
  rclcpp::shutdown();
  // 退出码可以直接被脚本/launch 复用：0 = 全部到达，1 = 有没到的点
  return ok ? 0 : 1;
}
