#!/usr/bin/env bash
# 回归测试：四种场景都要行为正确，且不能出现"goal 无人执行"的误判。
#
#   normal   正常：收到反馈后正常返回 result
#   silent   车在路上长时间无反馈（TF 也不在目标点附近），但稍后正常到点
#            ——复现"看门狗误判成重复服务器"的那次故障
#   stuck    车已到位但 waypoint_follower 不收尾（result 永不返回、反馈也停）
#            ——靠 TF 兜底继续
#   ghost    只有一个"抢答但不执行"的服务器：必须明确报错退出，不能傻等
#
# 用法：bash src/mission_sequencer/scripts/verify.sh [场景名...]
set +u      # ROS 的 setup.bash 会引用未定义变量

cd "$(dirname "$0")/../../.." || exit 1      # 到 ros_ws 根
source /opt/ros/humble/setup.bash
source install/setup.bash

CASES=("$@")
[ ${#CASES[@]} -eq 0 ] && CASES=(normal silent stuck ghost)

PORT=130
FAIL=0

for case_name in "${CASES[@]}"; do
    PORT=$((PORT + 1))
    export ROS_DOMAIN_ID=$PORT
    log=/tmp/mission_${case_name}.log
    : > "$log"

    case "$case_name" in
        normal) fake_args=() ;;
        silent) fake_args=(-p approach_silence:=10.0 -p travel_time:=0.5) ;;
        stuck)  fake_args=(-p stick_after_arrive:=true -p travel_time:=0.3) ;;
        ghost)  fake_args=() ;;
        *)      echo "未知场景：$case_name"; FAIL=1; continue ;;
    esac

    echo "================ $case_name ================"
    if [ "$case_name" = "ghost" ]; then
        # 只起幽灵服务器：抢答但从不执行
        ros2 run mission_sequencer ghost_action_server --ros-args \
            -p action:=/follow_waypoints -p node_name:=ghost_follow >> "$log" 2>&1 &
    else
        ros2 run mission_sequencer fake_mission_stack --ros-args \
            -p base_yaw_rad:=0.0 -p lifetime:=70.0 "${fake_args[@]}" >> "$log" 2>&1 &
    fi
    srv=$!
    sleep 5

    out=$(timeout 75 ros2 run mission_sequencer mission_sequencer --ros-args \
            -p server_timeout:=8.0 -p wait_before_rotate:=0.3 \
            -p arrive_hold:=1.0 \
            -p feedback_watchdog:=8.0 -p feedback_watchdog_grace:=30.0 2>&1)
    rc=$?
    echo "$out" | tail -9

    kill "$srv" 2>/dev/null
    wait "$srv" 2>/dev/null

    if [ "$case_name" = "ghost" ]; then
        if [ $rc -ne 0 ] && echo "$out" | grep -q "疑似重复的动作服务器"; then
            echo "[PASS] ghost：正确报错退出（rc=$rc）"
        else
            echo "[FAIL] ghost：应报错退出且提示重复服务器，实际 rc=$rc"; FAIL=1
        fi
    else
        if [ $rc -eq 0 ] && echo "$out" | grep -q "整条任务完成"; then
            if echo "$out" | grep -q "疑似重复的动作服务器"; then
                echo "[FAIL] $case_name：误判成重复服务器"; FAIL=1
            else
                echo "[PASS] $case_name（rc=0）"
            fi
        else
            echo "[FAIL] $case_name：rc=$rc 未完成"; FAIL=1
        fi
    fi
    echo
    sleep 2
done

[ $FAIL -eq 0 ] && echo "全部通过" || echo "有失败项"
exit $FAIL
