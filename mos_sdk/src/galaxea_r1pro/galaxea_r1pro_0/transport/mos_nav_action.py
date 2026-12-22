"""One ROS 2 goal on Jetson, assembled with mos_link, mos_observe and mos_reader."""
import math
import socket
import time


def nav_outcome(action, response, reason=None):
    # ROS GoalStatus and vendor status are independent. In particular, the two
    # actions encode cancellation with different numbers.
    result = response.result
    success = response.status == 4 and result.success and result.status == 0
    cancelled = response.status == 5 and not result.success and result.status == (
        1 if action == "/move_relative" else 2)
    state = "unknown"
    if success:
        state = "succeeded"
    elif cancelled:
        state = "failed" if reason == "timeout" else "cancelled"
    elif response.status in (4, 6):
        state = "failed"
    return dict(state=state, executed=True, target_reached=success,
                action_cancelled=cancelled, ros_status=response.status,
                status=result.status, success=result.success, message=result.message,
                cancel_reason=reason)


def nav_dispatch(node, client, goal, action, timeout, link, spin):
    feedback = {}

    def receive(msg):
        f = msg.feedback
        for key in ("progress", "distance_remaining", "angle_remaining"):
            value = getattr(f, key, None)
            if value is not None and math.isfinite(value):
                feedback[key] = value
        feedback["current_state"] = f.current_state

    link.report("ready", action=action)
    try:
        while not link.received:
            link.poll()
            spin(node, timeout_sec=.02)
        link.poll()
    except (ConnectionError, UserCancel) as exc:
        return dict(state="cancelled", executed=False, message=str(exc))

    link.report("dispatching", action=action)
    start = time.monotonic()
    future = client.send_goal_async(goal, feedback_callback=receive)
    handle = reason = cancel_deadline = None
    cancel_sent = False
    last_feedback = start
    while True:
        try:
            spin(node, timeout_sec=.04)
            now = time.monotonic()
            if handle is None and future.done():
                handle = future.result()
                if not handle.accepted:
                    return dict(state="failed", executed=False, message="Goal rejected", action=action)
                future = handle.get_result_async()
            if handle is not None and future.done():
                return dict(nav_outcome(action, future.result(), reason), action=action,
                            action_id=bytes(handle.goal_id.uuid).hex(), elapsed=now-start)
            if reason is None:
                link.poll()
                if now-start >= timeout:
                    reason = "timeout"
                elif handle is None and now-start > 4:
                    reason = "acceptance timeout"
                elif feedback and now-last_feedback >= .1:
                    link.report("navigating", action=action, **feedback)
                    last_feedback = now
        except Exception as exc:
            reason = reason or str(exc) or "lost connection"
        if reason is not None:
            if cancel_deadline is None:
                cancel_deadline = time.monotonic() + 3.
            if handle is not None and not cancel_sent:
                # Never cancel other clients' goals. A cancel ACK alone is
                # insufficient, wait for this goal's terminal action result.
                handle.cancel_goal_async()
                cancel_sent = True
            if time.monotonic() >= cancel_deadline:
                phase = "cancellation" if cancel_sent else "acceptance"
                return dict(state="unknown", message=f"Unconfirmed {phase}: {reason}")


GOAL_POSE_SUCCESS_STATES = {"goal reached", "completed", "success"}
GOAL_POSE_FAILURE_TOKENS = ("fail", "abort", "cancel", "error", "timeout", "blocked", "unreachable", "invalid")


def _gp_wrap_rad(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _gp_yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _gp_quat_from_yaw(yaw_rad):
    half = 0.5 * yaw_rad
    return (0.0, 0.0, math.sin(half), math.cos(half))


def _gp_pose_errors(cur, gx, gy, gyaw):
    xy_err = math.hypot(cur["x"] - gx, cur["y"] - gy)
    yaw_err_rad = _gp_wrap_rad(cur["yaw_rad"] - gyaw)
    return xy_err, math.degrees(yaw_err_rad)


def _gp_avg_samples(samples):
    n = len(samples)
    mx = sum(s[0] for s in samples) / n
    my = sum(s[1] for s in samples) / n
    mz = sum(s[2] for s in samples) / n
    myaw = math.atan2(sum(math.sin(s[3]) for s in samples), sum(math.cos(s[3]) for s in samples))
    return dict(
        x=round(mx, 5),
        y=round(my, 5),
        z=round(mz, 5),
        yaw_rad=round(myaw, 5),
        yaw_deg=round(math.degrees(myaw), 3),
    )


def run_goal_pose(node, request):
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.serialization import serialize_message
    from std_msgs.msg import Bool, Float32, String

    goal_cfg = request["plan"]["goal"]
    gx = float(goal_cfg["x"])
    gy = float(goal_cfg["y"])
    gyaw = float(goal_cfg["yaw_rad"])
    xy_tol = float(goal_cfg.get("xy_tol", 0.03))
    yaw_tol_deg = float(goal_cfg.get("yaw_tol_deg", 10.0))
    min_conf = float(goal_cfg.get("min_confidence", 0.0))
    force_nav = bool(goal_cfg.get("force_nav", False))
    timeout = float(request["timeout"])

    latest_odom = None
    odom_samples = []
    collecting = False
    latest_conf = None
    nav_active = None
    saw_active_true = False
    status_events = []
    latest_status = ""

    def on_odom(msg):
        nonlocal latest_odom
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        sample = (float(p.x), float(p.y), float(p.z), _gp_yaw_from_quat(o.x, o.y, o.z, o.w))
        latest_odom = sample
        if collecting:
            odom_samples.append(sample)

    def on_conf(msg):
        nonlocal latest_conf
        latest_conf = float(msg.data)

    def on_active(msg):
        nonlocal nav_active, saw_active_true
        nav_active = bool(msg.data)
        if nav_active:
            saw_active_true = True

    def on_status(msg):
        nonlocal latest_status
        latest_status = str(msg.data)
        status_events.append((time.monotonic(), latest_status))

    qos_latched = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )

    subs = []
    pubs = []
    with socket.socket(socket.AF_UNIX) as lock:
        lock.bind(b"\0af_mos_navigation")
        try:
            subs.append(node.create_subscription(Odometry, "/center_localization", on_odom, 10))
            subs.append(node.create_subscription(Float32, "/localization_confidence", on_conf, 10))
            subs.append(node.create_subscription(Bool, "/nav_core/navigation_active", on_active, qos_latched))
            subs.append(node.create_subscription(String, "/move_status", on_status, 10))
            goal_pub = node.create_publisher(PoseStamped, "/goal_pose", 1)
            interrupt_pub = node.create_publisher(String, "/interrupt_sign", 1)
            pubs.extend((goal_pub, interrupt_pub))

            def send_cancel():
                msg = String()
                msg.data = "[RESET] [CANCEL]"
                for _ in range(3):
                    interrupt_pub.publish(msg)
                    rclpy.spin_once(node, timeout_sec=0.04)
                    time.sleep(0.04)

            def collect_pose(n_frames=5, timeout_s=4.0):
                nonlocal collecting
                odom_samples.clear()
                collecting = True
                deadline = time.monotonic() + timeout_s
                while time.monotonic() < deadline and len(odom_samples) < n_frames:
                    rclpy.spin_once(node, timeout_sec=0.05)
                collecting = False
                if not odom_samples:
                    return None
                return _gp_avg_samples(odom_samples[-n_frames:])

            t_wait = time.monotonic()
            while time.monotonic() - t_wait < 4.0:
                rclpy.spin_once(node, timeout_sec=0.05)
                if goal_pub.get_subscription_count() > 0 and latest_odom is not None:
                    break
            if goal_pub.get_subscription_count() == 0:
                raise RuntimeError("/goal_pose unavailable (af_nav not running)")

            loc = obs_localization(node, 2.)
            if not loc["available"]:
                raise RuntimeError(loc["reason"])
            raw = read(node, {"op": "status"})
            if (raw["stopped"] or raw["soft_stop_state"] or raw["collision_detected"]
                    or raw["communication_timeouts"] or not raw["motor_errors"] or any(raw["motor_errors"])
                    or time.time() - loc["stamp"] > 1.):
                raise RuntimeError("MOS status not ready or localization stale")

            cur_pose = collect_pose(n_frames=5, timeout_s=3.0)
            if cur_pose is None:
                raise RuntimeError("No /center_localization pose samples")
            if latest_conf is not None and latest_conf < min_conf:
                raise RuntimeError(f"Localization confidence too low: {latest_conf:.1f}% < {min_conf:.1f}%")

            qx, qy, qz, qw = _gp_quat_from_yaw(gyaw)
            goal_msg = PoseStamped()
            goal_msg.header.frame_id = goal_cfg.get("frame_id", "map")
            goal_msg.header.stamp = node.get_clock().now().to_msg()
            goal_msg.pose.position.x = gx
            goal_msg.pose.position.y = gy
            goal_msg.pose.position.z = 0.0
            goal_msg.pose.orientation.x = qx
            goal_msg.pose.orientation.y = qy
            goal_msg.pose.orientation.z = qz
            goal_msg.pose.orientation.w = qw
            size = len(serialize_message(goal_msg))

            xy_err, yaw_err_deg = _gp_pose_errors(cur_pose, gx, gy, gyaw)
            within_tol = (xy_err <= xy_tol) and (abs(yaw_err_deg) <= yaw_tol_deg)

            if request.get("check_only") is True:
                return dict(
                    state="checked",
                    executed=False,
                    serialized_bytes=size,
                    localization=loc,
                    current_pose=cur_pose,
                    confidence=round(latest_conf, 2) if latest_conf is not None else None,
                    xy_err_m=round(xy_err, 5),
                    yaw_err_deg=round(yaw_err_deg, 3),
                    within_tol=within_tol,
                )
            if request.get("execute") is not True:
                raise ValueError("Execution disabled")

            link = Link()
            link.report("ready", action="/goal_pose")
            try:
                while not link.received:
                    link.poll()
                    rclpy.spin_once(node, timeout_sec=0.02)
                link.poll()
            except (ConnectionError, UserCancel) as exc:
                return dict(state="cancelled", executed=False, action="/goal_pose", message=str(exc))

            if within_tol and not force_nav:
                return dict(
                    state="succeeded",
                    executed=False,
                    skipped=True,
                    target_reached=True,
                    action="/goal_pose",
                    final_pose=cur_pose,
                    xy_err_m=round(xy_err, 5),
                    yaw_err_deg=round(yaw_err_deg, 3),
                    confidence=round(latest_conf, 2) if latest_conf is not None else None,
                    elapsed=0.0,
                )

            status_events.clear()
            saw_active_true = False
            link.report("dispatching", action="/goal_pose")
            sent_at = time.monotonic()
            goal_msg.header.stamp = node.get_clock().now().to_msg()
            goal_pub.publish(goal_msg)

            init_dist = max(xy_err, 0.01)
            last_report = sent_at
            reached_signal = False
            fail_reason = None
            cancel_reason = None

            while True:
                now = time.monotonic()
                elapsed = now - sent_at
                try:
                    rclpy.spin_once(node, timeout_sec=0.04)
                    link.poll()
                except (ConnectionError, UserCancel) as exc:
                    cancel_reason = str(exc) or "cancelled"
                    break

                while status_events:
                    ts, st = status_events.pop(0)
                    if ts < sent_at:
                        continue
                    low = st.strip().lower()
                    if low in GOAL_POSE_SUCCESS_STATES:
                        reached_signal = True
                        break
                    if any(tok in low for tok in GOAL_POSE_FAILURE_TOKENS):
                        fail_reason = f"Navigation status error: {st!r}"
                        break

                if reached_signal or fail_reason:
                    break

                if saw_active_true and nav_active is False and elapsed >= 1.0 and latest_odom is not None:
                    snap = dict(x=latest_odom[0], y=latest_odom[1], z=latest_odom[2], yaw_rad=latest_odom[3])
                    e_xy, e_yaw = _gp_pose_errors(snap, gx, gy, gyaw)
                    if e_xy <= xy_tol and abs(e_yaw) <= yaw_tol_deg:
                        reached_signal = True
                        break

                if elapsed >= timeout:
                    cancel_reason = "timeout"
                    break

                if now - last_report >= 0.2 and latest_odom is not None:
                    snap = dict(x=latest_odom[0], y=latest_odom[1], z=latest_odom[2], yaw_rad=latest_odom[3])
                    e_xy, e_yaw = _gp_pose_errors(snap, gx, gy, gyaw)
                    prog = max(0.0, min(0.95, 1.0 - e_xy / init_dist))
                    link.report(
                        "navigating",
                        action="/goal_pose",
                        progress=round(prog, 3),
                        distance_remaining=round(e_xy, 4),
                        yaw_err_deg=round(e_yaw, 2),
                        current_state=latest_status or ("active" if nav_active else "moving"),
                    )
                    last_report = now

            elapsed = time.monotonic() - sent_at
            if cancel_reason is not None:
                send_cancel()
                state = "failed" if cancel_reason == "timeout" else "cancelled"
                return dict(
                    state=state,
                    executed=True,
                    target_reached=False,
                    action_cancelled=True,
                    action="/goal_pose",
                    cancel_reason=cancel_reason,
                    message=f"Navigation {cancel_reason}",
                    elapsed=round(elapsed, 3),
                )

            if fail_reason is not None:
                send_cancel()
                return dict(
                    state="failed",
                    executed=True,
                    target_reached=False,
                    action_cancelled=False,
                    action="/goal_pose",
                    message=fail_reason,
                    elapsed=round(elapsed, 3),
                )

            # 停稳后复核最终定位精度（与 mos2-nav-pick 一致）
            settle_until = time.monotonic() + 0.6
            while time.monotonic() < settle_until:
                rclpy.spin_once(node, timeout_sec=0.05)
            final_pose = collect_pose(n_frames=5, timeout_s=4.0)
            if final_pose is None:
                return dict(
                    state="failed",
                    executed=True,
                    target_reached=False,
                    action="/goal_pose",
                    message="Failed to read /center_localization after arrival",
                    elapsed=round(time.monotonic() - sent_at, 3),
                )
            final_xy, final_yaw_deg = _gp_pose_errors(final_pose, gx, gy, gyaw)
            ok_tol = (final_xy <= xy_tol) and (abs(final_yaw_deg) <= yaw_tol_deg)
            return dict(
                state="succeeded" if ok_tol else "failed",
                executed=True,
                skipped=False,
                target_reached=ok_tol,
                action_cancelled=False,
                action="/goal_pose",
                final_pose=final_pose,
                xy_err_m=round(final_xy, 5),
                yaw_err_deg=round(final_yaw_deg, 3),
                confidence=round(latest_conf, 2) if latest_conf is not None else None,
                message="" if ok_tol else (
                    f"Arrival error out of tolerance: xy={final_xy*100:.2f}cm (limit {xy_tol*100:.1f}cm), "
                    f"yaw={final_yaw_deg:+.2f}deg (limit {yaw_tol_deg:.1f}deg)"
                ),
                elapsed=round(time.monotonic() - sent_at, 3),
            )
        finally:
            for sub in subs:
                try:
                    node.destroy_subscription(sub)
                except Exception:
                    pass
            for pub in pubs:
                try:
                    node.destroy_publisher(pub)
                except Exception:
                    pass


def run_navigation(node, request):
    plan = request["plan"]
    action = plan["action"]
    if action == "/goal_pose":
        return run_goal_pose(node, request)
    from mos_nav_interface.action import MoveRelative, StringGoal
    from rclpy.action import ActionClient
    from rclpy.serialization import serialize_message
    cls = {"/move_relative": MoveRelative, "/execute_target": StringGoal}[action]
    goal = cls.Goal(**plan["goal"])
    size = len(serialize_message(goal))
    with socket.socket(socket.AF_UNIX) as lock:
        lock.bind(b"\0af_mos_navigation")
        client = ActionClient(node, cls, action)
        try:
            if not client.wait_for_server(timeout_sec=3.):
                raise RuntimeError(action+" unavailable")
            loc = obs_localization(node, 2.)
            if not loc["available"]:
                raise RuntimeError(loc["reason"])
            raw = read(node, {"op": "status"})
            if (raw["stopped"] or raw["soft_stop_state"] or raw["collision_detected"]
                    or raw["communication_timeouts"] or not raw["motor_errors"] or any(raw["motor_errors"])
                    or time.time()-loc["stamp"] > 1.):
                raise RuntimeError("MOS status not ready or localization stale")
            if request.get("check_only") is True:
                return dict(state="checked", executed=False, serialized_bytes=size, localization=loc)
            if request.get("execute") is not True:
                raise ValueError("Execution disabled")
            return nav_dispatch(node, client, goal, action, request["timeout"], Link(), rclpy.spin_once)
        finally:
            client.destroy()

