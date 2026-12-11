#!/usr/bin/env bash
# 验证 arrive_radius 自动跟随 nav2 的 xy_goal_tolerance。
# 用法：bash scripts/check_radius.sh <tolerance> [场景]
set +u
ROOT=$(cd "$(dirname "$0")/../../.." && pwd) || exit 1; cd "$ROOT"
source /opt/ros/humble/setup.bash
source install/setup.bash
TOL=$1
CASE=${2:-normal}
export ROS_DOMAIN_ID=$((140 + RANDOM % 40))

extra=()
[ "$CASE" = "stuck" ] && extra=(-p stick_after_arrive:=true -p travel_time:=0.3)
[ "$CASE" = "silent" ] && extra=(-p approach_silence:=10.0 -p travel_time:=0.5)

ros2 run mission_sequencer fake_mission_stack --ros-args \
    -p base_yaw_rad:=0.0 -p lifetime:=70.0 -p xy_goal_tolerance:="${TOL}" \
    "${extra[@]}" > /tmp/rad_$TOL.log 2>&1 &
srv=$!
sleep 5
timeout 70 ros2 run mission_sequencer mission_sequencer --ros-args \
    -p server_timeout:=8.0 -p wait_before_rotate:=0.3 -p feedback_watchdog:=8.0 \
    -p feedback_watchdog_grace:=30.0 2>&1 | grep -E "到达兜底|xy_goal_tolerance|TF 确认|已到达|整条任务完成|疑似重复|任务未完成"
echo "--- case=$CASE tol=$TOL ---"
kill $srv 2>/dev/null; wait $srv 2>/dev/null
