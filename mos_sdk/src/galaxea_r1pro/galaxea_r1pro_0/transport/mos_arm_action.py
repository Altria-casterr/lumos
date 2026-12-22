"""P20 planning worker. Runs in a dedicated SSH session on the ROS host.

The reader supplies ROS message types, joint_vector, check_health, measured and
pose_error. This worker never retries goals or clears a controller stop.
"""
import time
import math
import fcntl

if __name__ != "__main__":
    from .mos_link import Link, UserCancel
    from .mos_joint_action import check_health, difference, joint_vector
    from .mos_right_action import measured, pose_error

ARMS = ("left", "right")


def validate_arm_step(plan, start, tcp):
    """Check the request and held target. MOS plans and evaluates the joint path."""
    selected = plan["selected"]
    if selected not in (["left"], ["right"], ["left", "right"]):
        raise ValueError("Invalid arm selection")
    cart = plan["kind"] == "cartesian"
    if (plan["kind"] not in ("joint", "cartesian") or len(start) != 14
            or not all(map(math.isfinite, start))):
        raise ValueError("Expected P20 arm plan")
    rate = plan["speed_rate"]
    if isinstance(rate, bool) or not isinstance(rate, (int, float)) or not math.isfinite(rate):
        raise ValueError("Expected a finite speed_rate")
    if not cart:
        goal = plan["positions_rad"]
        if len(goal) != 14 or not all(map(math.isfinite, goal)):
            raise ValueError("Expected 14 finite joint angles")
        for i, side in enumerate(ARMS):
            sl = slice(7*i, 7*i+7)
            if side not in selected and goal[sl] != start[sl]:
                raise ValueError("Unexpected held-arm joint target")
        return
    if plan["frame_id"] != "body_link":
        raise ValueError("Expected body_link")
    for side in ARMS:
        goal = plan["targets"][side]
        dp, dr = pose_error(tcp[side], goal)
        if side not in selected and (dp > .003 or dr > .012):
            raise ValueError("Unexpected held TCP target")


class ArmMonitor:
    def __init__(self, node, request, link):
        self.node = node
        self.link = link
        self.plan = request["plan"]
        self.cart = self.plan["kind"] == "cartesian"
        self.mode = 4 if self.cart else 3
        self.start = request["expected"]
        self.tcp = request["tcp"]
        self.height = request["height"]
        self.msgs = {}
        self.subs = []

    def subscribe(self):
        from tf2_msgs.msg import TFMessage
        def receiver(key):
            def receive(msg):
                self.msgs[key] = msg
            return receive
        def tf(msg):
            for tr in msg.transforms:
                if tr.header.frame_id != "real_robot/body_link":
                    continue
                for side in ARMS:
                    if tr.child_frame_id == "real_robot/mos_sdk/" + side + "_tcp":
                        self.msgs[side] = tr
        for key, topic, cls in (("s", STATUS, RobotStatus), ("a", JOINTS, JointState),
                                ("d", "/desired_robot/joint_states", JointState)):
            self.subs.append(self.node.create_subscription(cls, topic, receiver(key), qos_profile_sensor_data))
        self.subs.append(self.node.create_subscription(TFMessage, "/tf", tf, qos_profile_sensor_data))

    def spin(self):
        rclpy.spin_once(self.node, timeout_sec=.01)

    def fresh(self):
        return len(self.msgs) == 5 and all(-.03 <= time.time()-stamp(m) < .18 for m in self.msgs.values())

    def sample(self, mode, old_seq=None):
        self.link.poll()
        if not self.fresh():
            raise RuntimeError("Stale robot feedback")
        s = self.msgs["s"]
        check_health(s, mode)
        p = s.plan_status
        superseded = (old_seq is not None and p.sequence == old_seq and p.finished
                      and p.reference_finished and p.error_code == 4)
        if p.plan_cmd_reject_code or (p.error_code and not superseded):
            raise RuntimeError(f"Controller fault or rejection: {p}")
        a = joint_vector(self.msgs["a"])
        d = joint_vector(self.msgs["d"])
        v = max(map(abs, joint_vector(self.msgs["a"], "velocity")))
        tcp = {side: measured(self.msgs[side]) for side in ARMS}
        if not abs(s.body_height - self.height) < .003:
            raise RuntimeError("Body height changed")
        return s, a, d, v, tcp

    def ready(self, mode=None, old_seq=None):
        self.msgs.clear()
        end = time.monotonic() + 2.5
        stable = None
        while time.monotonic() < end:
            self.spin()
            self.link.poll()
            if not self.fresh():
                stable = None
                continue
            current = self.msgs["s"].control_mode
            if current not in (3, 4) or (mode is not None and current != mode):
                raise RuntimeError("Expected stationary planning mode")
            s, a, d, v, tcp = self.sample(current, old_seq)
            if (not s.is_planning_completed or not s.plan_status.finished or
                    difference(a, self.start) > .008 or difference(d, self.start) > .012):
                raise RuntimeError("Plan busy or starting posture changed")
            for side in ARMS:
                dp, dr = pose_error(tcp[side], self.tcp[side])
                if dp > .004 or dr > .015:
                    raise RuntimeError("TCP start changed")
            key = (current, s.plan_status.sequence)
            if v >= .035 or not self.link.received:
                stable = None
            elif stable is None or stable[0] != key or difference(stable[2], a) > .002:
                stable = key, time.monotonic(), a
            elif time.monotonic()-stable[1] >= .25:
                return key
        raise TimeoutError("No fresh stationary start")

    def track(self, a, d, tcp):
        errors = {}
        for i, side in enumerate(ARMS):
            sl = slice(i*7, i*7+7)
            if self.cart:
                if side not in self.plan["selected"]:
                    dp, dr = pose_error(tcp[side], self.tcp[side])
                    if dp > .006 or dr > .025:
                        raise RuntimeError(f"{side} held TCP moved")
                dp, dr = pose_error(tcp[side], self.plan["targets"][side])
                errors[side] = [dp, dr]
            else:
                q = self.plan["positions_rad"][sl]
                # Report joint errors for diagnostics. MOS owns target_reached.
                errors[side] = [difference(a[sl], q), difference(d[sl], q)]
        return errors

    def cancel(self, handle, outcome, seq):
        """Only cancel this goal. Verify cancellation and stationary feedback separately."""
        cancel = handle.cancel_goal_async()
        deadline = time.monotonic()+2.5
        since = None
        while time.monotonic() < deadline:
            self.spin()
            if not (cancel.done() and outcome.done() and self.fresh()):
                continue
            from action_msgs.msg import GoalStatus
            if outcome.result().status != GoalStatus.STATUS_CANCELED:
                return False
            s = self.msgs["s"]
            v = max(map(abs, joint_vector(self.msgs["a"], "velocity")))
            stationary = (s.plan_status.sequence == seq and s.plan_status.finished
                          and s.is_planning_completed and s.soft_stop_state == 2
                          and not s.motor_status.communication_consecutive_timeout_count and v < .035)
            since = (since or time.monotonic()) if stationary else None
            if since and time.monotonic()-since > .2:
                return True
        return False

    def switch(self):
        from mos_sdk_msgs.srv import SetControlMode
        client = self.node.create_client(SetControlMode, "/sdk/set_control_mode")
        try:
            if not client.service_is_ready():
                if not client.wait_for_service(timeout_sec=.6):
                    raise RuntimeError("Mode service unavailable")
            self.link.poll()
            result = client.call_async(SetControlMode.Request(mode=self.mode))
            end = time.monotonic()+1.5
            while not result.done():
                self.spin()
                self.link.poll()
                if time.monotonic() > end:
                    raise TimeoutError("Mode switch unconfirmed")
            if not result.result().success:
                raise RuntimeError(result.result().message)
        finally:
            self.node.destroy_client(client)

    def execute(self, action, goal, req):
        from action_msgs.msg import GoalStatus
        mode, seq = self.ready()
        if req.get("check_only") is True:
            return dict(state="checked", executed=False, sequence=seq, mode=mode,
                        required_mode=self.mode, serialized=preview_message(self.plan))
        if req.get("execute") is not True:
            raise PermissionError("Dispatch not authorized")
        old_seq = None
        if mode != self.mode:
            if req.get("allow_mode_switch") is not True:
                raise RuntimeError("Mode switch required but disabled")
            self.switch()
            old_seq = seq
            if self.ready(self.mode, seq)[1] != seq:
                raise RuntimeError("Plan changed during mode switch")
        self.link.poll()
        t0 = time.monotonic()
        self.link.report("dispatching", previous_sequence=seq)
        future = action.send_goal_async(goal)
        while not future.done():
            self.spin()
            if time.monotonic()-t0 > 1.5:
                return dict(state="unknown", message="Acceptance unknown, inspect robot before retry")
        handle = future.result()
        if not handle.accepted:
            return dict(state="failed", message="ROS goal rejected")
        action_id = bytes(handle.goal_id.uuid).hex()
        outcome = handle.get_result_async()
        stable = None
        next_update = 0.
        try:
            while time.monotonic()-t0 < 18:
                self.spin()
                s, a, d, v, tcp = self.sample(self.mode, old_seq)
                p = s.plan_status
                if p.sequence not in (seq, seq+1):
                    raise RuntimeError("Unexpected planner sequence")
                errors = self.track(a, d, tcp)
                if time.monotonic() >= next_update:
                    self.link.report("tracking", action_id=action_id, sequence=p.sequence,
                                     errors=errors, elapsed=time.monotonic()-t0)
                    next_update = time.monotonic()+.15
                if not outcome.done():
                    continue
                response = outcome.result()
                if response.status != GoalStatus.STATUS_SUCCEEDED or not response.result.success:
                    raise RuntimeError("Action failed: " + response.result.message)
                if response.result.status.sequence != seq+1:
                    raise RuntimeError("Action result sequence mismatch")
                ok = (p.sequence == seq+1 and p.finished and p.reference_finished
                      and s.is_planning_completed and p.feedback_valid and p.target_reached
                      and 0 <= p.feedback_age_s < .15 and v < .035)
                if self.cart:
                    ok = ok and all(dp <= .004 and dr <= .015 for dp, dr in errors.values())
                if not ok:
                    stable = None
                elif stable is None or difference(a, stable[1]) > .002:
                    stable = time.monotonic(), a
                if stable and time.monotonic()-stable[0] > .25:
                    return dict(state="succeeded", action_id=action_id, sequence=p.sequence,
                                target_reached=True, actual=a, tcp=tcp, errors=errors,
                                elapsed=time.monotonic()-t0)
            raise TimeoutError("Arrival unconfirmed")
        except Exception as exc:
            if outcome.done():
                return dict(state="failed", message=str(exc), action_id=action_id)
            confirmed = self.cancel(handle, outcome, seq+1)
            state = ("cancelled" if isinstance(exc, UserCancel) else "failed") if confirmed else "unknown"
            return dict(state=state, held=confirmed, message=str(exc), action_id=action_id,
                        sequence=seq+1 if confirmed else None)


def run_arm(node, req):
    from rclpy.action import ActionClient
    from mos_sdk_msgs.action import JointPlan, CartesianPlan
    plan = req["plan"]
    link = Link()
    link.report("validating")
    monitor = ArmMonitor(node, req, link)
    validate_arm_step(plan, monitor.start, monitor.tcp)
    kind = CartesianPlan if monitor.cart else JointPlan
    with open("/tmp/af_left_joint_action.lock", "a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        action = ActionClient(node, kind, "/sdk/arm/"+plan["kind"]+"_plan_action")
        try:
            monitor.subscribe()
            if not action.wait_for_server(timeout_sec=1.):
                raise RuntimeError("ROS action unavailable")
            return monitor.execute(action, arm_goal(plan), req)
        except UserCancel:
            return dict(state="cancelled", executed=False, held=False, message="Cancelled before goal")
        finally:
            for sub in monitor.subs:
                node.destroy_subscription(sub)
            action.destroy()

