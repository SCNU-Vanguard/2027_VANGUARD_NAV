#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 rclpy 的 action 异步接口包成"发一个 goal，然后阻塞等结果"的同步调用。

为什么不用 ``spin_until_future_complete``：

* 本节点是**顺序脚本**，主线程从头跑到尾，用同步等待最直观；
* 但等待期间还要做别的事（比如给 ``/gimbal_telec_state`` 保持心跳、打反馈日志），
  而 ``spin_until_future_complete`` 不接受"每个周期干点别的"的钩子。
  所以这里自己写 ``spin_once`` 循环，顺手把 ``tick`` 回调塞进去。

注意：Humble 的 ``RcutilsLogger`` **不支持** ``%`` 占位符 + 位置参数，
所以本文件里的日志一律用 f-string 先拼好再传。

所有函数都在主线程调用，不要在回调里调（会死锁）。
"""

import time

import rclpy


def spin_until(node, future, timeout, tick=None):
    """自旋直到 ``future`` 完成；返回 True = 已完成，False = 超时/被 shutdown。

    ``timeout`` 秒；<= 0 表示不限时（只靠 rclpy.ok() 兜底）。
    ``tick`` 每轮都调一次，用来做心跳、限频日志这类"随手活儿"。
    """
    start = time.monotonic()
    while rclpy.ok():
        if future.done():
            return True
        if timeout > 0.0:
            remaining = timeout - (time.monotonic() - start)
            if remaining <= 0.0:
                return False
        else:
            remaining = 0.05
        rclpy.spin_once(node, timeout_sec=min(0.05, max(remaining, 0.001)))
        if tick is not None:
            tick()
    return future.done()


def spin_for(node, seconds, tick=None):
    """纯粹自旋一段时间，让订阅/动作回调照常跑。``tick`` 每轮调用一次。"""
    if seconds <= 0.0:
        return
    start = time.monotonic()
    while rclpy.ok() and time.monotonic() - start < seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
        if tick is not None:
            tick()


def send_goal_and_wait(
    node,
    client,
    goal,
    action_label,
    action_name=None,
    logger=None,
    feedback_cb=None,
    tick=None,
    response_timeout=5.0,
    goal_timeout=0.0,
    feedback_watchdog=None,
    feedback_watchdog_grace=None,
    success_probe=None,
    max_attempts=5,
    retry_delay=1.0,
):
    """发一个 goal 并等它结束，返回 ``(status, result, error, success_by_probe)``。

    * ``status``: ``action_msgs/msg/GoalStatus`` 里的整数；发不出去 / 被反复拒绝时为 None
    * ``result``: 动作的 result 消息；拿不到时为 None
    * ``error``: 空字符串表示"流程走完了，成败看 status 和 result"，非空则是调用层错误
    * ``success_by_probe``: ``success_probe`` 判为成立而过早收尾时为 True（此时 status/result
      可能都是 None）

    为什么允许重发：动作服务器刚起来时本机可能还没发现它，``send_goal_async`` 的请求
    会被 DDS **静默丢弃**且不给任何错误，所以没收到 goal 响应就重发几次；
    另外 waypoint_follower 在 nav2 启动初期会直接**拒绝** goal（lifecycle 还没 active），
    这种也按"稍后重试"处理。

    ``feedback_watchdog``：goal 被接受后，如果超过这个秒数**一帧反馈都没收到**，就判为
    "有人在替服务器抢答"（同名动作起了两个服务器，rclpy 客户端只认第一个响应、丢弃其余
    的，于是拿到的 goal handle 指向一份没人执行的 goal，``get_result_async`` 会永远
    pending，任务就卡死在这儿）。此时打日志、cancel、返回错误，让上层不要傻等
    ``goal_timeout``（waypoint_follower 默认 300 s，卡住看日志会很像死循环）。
    """
    log = logger if logger is not None else node.get_logger()

    seen_feedback = {'count': 0, 'last': time.monotonic()}

    def _feedback_wrapper(msg):
        # 本函数会在 goal 结束后继续被调用（迟到的反馈），此时字典已清空，直接丢弃
        if not seen_feedback:
            return
        seen_feedback['count'] += 1
        seen_feedback['last'] = time.monotonic()
        if feedback_cb is not None:
            feedback_cb(msg)

    handle = None
    for attempt in range(1, max_attempts + 1):
        future = client.send_goal_async(goal, feedback_callback=_feedback_wrapper)
        if not spin_until(node, future, response_timeout, tick):
            log.warning(
                f'{action_label}: 发出 goal 后 {response_timeout:.1f} s 没有响应'
                f'（第 {attempt}/{max_attempts} 次），稍后重发')
            spin_for(node, retry_delay, tick)
            continue

        handle = future.result()
        if handle is not None and handle.accepted:
            break

        handle = None
        log.warning(
            f'{action_label}: goal 被拒绝（第 {attempt}/{max_attempts} 次），'
            '动作服务器很可能还没 active')
        spin_for(node, retry_delay, tick)

    if handle is None:
        return None, None, (
            f'{action_label}: goal 连续 {max_attempts} 次被拒绝或没有响应'
            '（服务器没起？命名空间/动作名不匹配？用 ros2 action list 确认）'), False

    result_future = handle.get_result_async()

    def _wait_result(timeout):
        """返回 (status, result, probe_hit)；超时返回 (None, None, False)。

        ``success_probe`` 每个周期调一次，返回 True 就提前收尾（并 cancel goal）。
        """
        t0 = time.monotonic()
        while rclpy.ok():
            if result_future.done():
                wrapped = result_future.result()
                return wrapped.status, wrapped.result, False
            if timeout > 0.0 and time.monotonic() - t0 >= timeout:
                return None, None, False
            rclpy.spin_once(node, timeout_sec=0.05)
            if tick is not None:
                tick()
            if success_probe is not None and success_probe():
                return None, None, True
        if result_future.done():
            wrapped = result_future.result()
            return wrapped.status, wrapped.result, False
        return None, None, False

    # 1) 先等"有没有人开始执行"：一个真的在跑这条 goal 的服务器（waypoint_follower）
    #    一定会在 SOON 内发至少一帧反馈。等不到时**不能立刻判死**：接近目标点时
    #    waypoint_follower 只在切换航点才发反馈，最后几米可能十几秒静默。所以这里
    #    分两段：先给 feedback_watchdog 秒；还没动静就看 success_probe（TF 是否已在
    #    目标点附近）——在附近就继续等（最多到 feedback_watchdog_grace），
    #    真的离目标还很远才判定"这个 goal 被没人执行的服务器抢答了"。
    grace = feedback_watchdog_grace if feedback_watchdog_grace and feedback_watchdog_grace > 0 \
        else None

    if feedback_watchdog and feedback_watchdog > 0.0 and seen_feedback['count'] == 0:
        status, result, probe_hit = _wait_result(feedback_watchdog)
        if probe_hit or status is not None:
            seen_feedback.clear()
            return status, result, '', probe_hit

        if grace and success_probe is not None:
            log.warning(
                f'{action_label}: {feedback_watchdog:.0f} s 内没有反馈（接近目标点时'
                'waypoint_follower 本来就不发反馈是正常的），继续观察到 '
                f'{grace:.0f} s，或由 TF 判到达')
            status, result, probe_hit = _wait_result(max(0.0, grace - feedback_watchdog))
            if probe_hit or status is not None:
                seen_feedback.clear()
                return status, result, '', probe_hit
            if seen_feedback['count'] > 0:
                # 这段时间里收到反馈了，说明有人在跑，转去正常等结果
                log.info(f'{action_label}: 收到反馈（共 {seen_feedback["count"]} 帧），继续等结果')
            else:
                log.error(
                    f'{action_label}: goal 已接受但 {grace:.0f} s 内一帧反馈都没收到，'
                    '且 TF 也没显示到达目标点附近——这个 goal 大概率被**没人执行**的'
                    '同名动作服务器抢答了（同名动作起了多个 server 时，客户端只采用第一个'
                    '响应、丢弃其余的）。'
                    f'排查：ros2 action info {action_name or action_label} -t 看 Action servers '
                    '是否是 1；ps -ef | grep -E "waypoint_follower|rotate_to_angle_server" '
                    '杀掉多余进程。现在取消该 goal。')
                handle.cancel_goal_async()
                spin_for(node, 1.0, tick)
                seen_feedback.clear()
                return None, None, (
                    f'{action_label}: goal 无人执行（{grace:.0f} s 无反馈且未接近目标点），'
                    '疑似重复的动作服务器'), False
        else:
            log.error(
                f'{action_label}: goal 已接受但 {feedback_watchdog:.0f} s 内一帧反馈都没收到，'
                '判定为"goal 无人执行"（同名动作起了多个服务器时，客户端只采用第一个响应、'
                f'丢弃其余的）。排查：ros2 action info {action_name or action_label} -t 看 '
                'Action servers 是否是 1；ps -ef | grep -E "waypoint_follower|'
                'rotate_to_angle_server" 杀掉多余进程。现在取消该 goal。')
            handle.cancel_goal_async()
            spin_for(node, 1.0, tick)
            seen_feedback.clear()
            return None, None, (
                f'{action_label}: goal 无人执行（{feedback_watchdog:.0f} s 无反馈），'
                '疑似重复的动作服务器'), False

    # 2) 正常等待结果（期间 success_probe 可能判定"其实已经到位了"）
    status, result, probe_hit = _wait_result(goal_timeout)
    if probe_hit:
        handle.cancel_goal_async()
        spin_for(node, 1.0, tick)
        seen_feedback.clear()
        return None, None, '', True
    if status is None:
        if not rclpy.ok():
            seen_feedback.clear()
            return None, None, f'{action_label}: 等待中被 shutdown', False
        log.error(f'{action_label}: 等结果超过 {goal_timeout:.1f} s，请求取消')
        handle.cancel_goal_async()
        spin_for(node, 1.0, tick)
        seen_feedback.clear()
        return None, None, f'{action_label}: 等结果超时（{goal_timeout:.1f} s）', False
    seen_feedback.clear()
    return status, result, '', False