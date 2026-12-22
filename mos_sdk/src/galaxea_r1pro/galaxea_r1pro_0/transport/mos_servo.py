"""Paired 100 Hz CartesianServo stream. Executed on Jetson in one isolated session."""
import math
import time

if __name__ != "__main__":
    from .mos_arm_action import ArmMonitor, ARMS
    from .mos_right_action import measured, pose_error
    from .mos_link import Link, UserCancel
    from .mos_joint_action import check_health, joint_vector

SERVO_TASKS = ("control_single_arm_trajectory", "control_both_arms_trajectory")
SERVO_TOPICS = {s: f"/sdk/arm/{s}_cartesian_servo_cmd" for s in ARMS}
HZ = 100


def positive(value):
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise ValueError("Expected a finite positive speed or timeout")
    return float(value)


def servo_request(backend, task, data):
    from ..backends.mos_targets import pose
    if task not in SERVO_TASKS:
        raise ValueError(task)
    single = task == SERVO_TASKS[0]
    keys = {"waypoints", "frame_id", "linear_speed", "angular_speed", "timeout",
            "invocation_id", "execute", "preview"}
    if single:
        keys.add("axis")
    if data.keys()-keys or ("execute" in data and "preview" in data):
        raise ValueError(f"Unexpected or conflicting servo fields: {data.keys()-keys}")
    if data.get("frame_id", "body_link") != "body_link":
        raise ValueError("MOS CartesianServo requires body_link")
    sides = [data.get("axis")] if single else list(ARMS)
    if sides[0] not in ARMS:
        raise ValueError("Specify axis left or right")
    points = data.get("waypoints")
    if not isinstance(points, list) or not points:
        raise ValueError("Expected a non-empty waypoint array")
    waypoints = []
    for point in points:
        if not isinstance(point, dict):
            raise ValueError("Expected waypoint object")
        pair = {}
        fields = set()
        for side in sides:
            prefix = "" if single else side+"_"
            pos, quat = prefix+"position", prefix+"orientation"
            fields.update((pos,quat))
            if not all(isinstance(point.get(k), (list,tuple)) for k in (pos,quat)):
                raise ValueError(f"Expected {pos} and {quat} arrays")
            pair[side] = pose(point[pos],point[quat])
        if set(point) != fields:
            raise ValueError("Unexpected waypoint fields")
        waypoints.append(pair)
    plan = dict(kind="cartesian_servo", frame_id="body_link", selected=sides, waypoints=waypoints,
                linear_speed=positive(data.get("linear_speed",.05)),
                angular_speed=positive(data.get("angular_speed",.3)), frequency_hz=HZ)
    timeout = positive(data.get("timeout",60.))
    current = backend.arm_feedback()
    if (not current["stationary"] or current["stopped"] or current["soft_stop_state"]
            or current["collision_detected"] or current["mode_id"] not in (3,4)):
        raise RuntimeError("Need a healthy stationary start")
    req = dict(plan=plan, tcp=current["tcp"], height=current["torso"]["body_joint_m"],
               expected=current["joints"]["positions_rad"], timeout=timeout,
               allow_mode_switch=backend.profile.options.get("allow_mode_switch") is True)
    _, ticks = servo_segments(plan,req["tcp"])
    if ticks/HZ >= timeout:
        raise ValueError(f"timeout must exceed nominal duration {ticks/HZ:.3f}s plus settling")
    return req


def aligned(a,b):
    q = b["orientation"]
    if sum(x*y for x,y in zip(a["orientation"],q)) < 0:
        q = [-x for x in q]
    return dict(position=b["position"], orientation=q)


def servo_segments(plan, start):
    # The maximum derivative of the quintic time law is 1.875.
    spans = []
    total = 0
    for point in plan["waypoints"]:
        goal = {s: aligned(start[s],point[s]) if s in point else start[s] for s in ARMS}
        duration = 0.
        for s in ARMS:
            dp, dr = pose_error(start[s],goal[s])
            duration = max(duration,dp/plan["linear_speed"],dr/plan["angular_speed"])
        ticks = max(1,math.ceil(1.875*duration*HZ))
        spans.append((start,goal,ticks))
        total += ticks
        start = goal
    return spans,total


def interpolate_tcp(a,b,u):
    if a is b or u == 0:
        return a
    if u == 1:
        return b
    f = u**3*(10+u*(-15+6*u))
    xyz = [x+f*(y-x) for x,y in zip(a["position"],b["position"])]
    p,q = a["orientation"],b["orientation"]
    theta = math.acos(min(1.,max(0.,sum(x*y for x,y in zip(p,q)))))
    if theta < 1e-6:
        l,r = 1-f,f
    else:
        l,r = (math.sin(v*theta)/math.sin(theta) for v in (1-f,f))
    rot = [l*x+r*y for x,y in zip(p,q)]
    norm = math.hypot(*rot)
    return dict(position=xyz,orientation=[x/norm for x in rot])


def servo_frames(spans):
    yield 0,spans[0][0]
    for index,(start,goal,ticks) in enumerate(spans,1):
        for i in range(1,ticks+1):
            yield index,{s:interpolate_tcp(start[s],goal[s],i/ticks) for s in ARMS}


def servo_message(target, timestamp):
    from geometry_msgs.msg import PoseStamped
    msg = PoseStamped()
    msg.header.frame_id = "body_link"
    msg.header.stamp = timestamp
    p,q = msg.pose.position,msg.pose.orientation
    p.x,p.y,p.z = target["position"]
    q.x,q.y,q.z,q.w = target["orientation"]
    return msg


class ServoMonitor(ArmMonitor):
    def endpoints(self, pubs):
        for side,topic in SERVO_TOPICS.items():
            subs = self.node.get_subscriptions_info_by_topic(topic)
            if not any(e.node_name=="mos_sdk_interface" and e.topic_type=="geometry_msgs/msg/PoseStamped"
                       for e in subs):
                raise RuntimeError("Missing servo subscriber: "+topic)
            if self.node.count_publishers(topic)>int(side in pubs):
                raise RuntimeError("Competing servo publisher: "+topic)
            if pubs and not pubs[side].get_subscription_count():
                raise RuntimeError("Servo subscriber disconnected")

    def feedback(self, mode):
        if not self.fresh():
            raise RuntimeError("Stale servo feedback")
        check_health(self.msgs["s"],mode)
        j = self.msgs["a"]
        h = j.position[list(j.name).index("body_joint")]
        if not abs(h-self.height)<.003 or not abs(self.msgs["s"].body_height-self.height)<.003:
            raise RuntimeError("Lift moved during servo")
        return {s:measured(self.msgs[s]) for s in ARMS},max(map(abs,joint_vector(j,"velocity")))

    def wait_mode(self, mode):
        self.msgs.clear()
        end = time.monotonic()+1.5
        while time.monotonic()<end:
            self.spin()
            if self.fresh() and self.msgs["s"].control_mode==mode:
                return self.feedback(mode)
        raise TimeoutError("Mode change not observed")

    def restore(self, original):
        # A cancelled session no longer receives heartbeats. Only restore
        # the original planning mode after measured standstill.
        class Restoring:
            def poll(self):
                pass
        self.link = Restoring()
        self.mode = original
        self.switch()
        tcp,v = self.wait_mode(original)
        if v>=.035:
            raise RuntimeError("Standstill not confirmed after returning to planning")
        return tcp

    def stream(self, spans, total, timeout, send, endpoint_check):
        start = due = time.monotonic()
        frames = servo_frames(spans)
        stable = previous = None
        max_gap = 0.
        count = 0
        index, pair = next(frames)
        last_report = -1.
        while True:
            now = time.monotonic()
            while now < due:
                rclpy.spin_once(self.node,timeout_sec=min(.002,due-now))
                now = time.monotonic()
            self.link.poll()
            actual,velocity = self.feedback(2)
            errors = {s:pose_error(actual[s],pair[s]) for s in ARMS}
            if any(dp>.03 or dr>.12 for dp,dr in errors.values()):
                raise RuntimeError(f"Excessive servo tracking error: {errors}")
            if now-start>=timeout:
                raise TimeoutError("Trajectory timeout")
            if count%10==0:
                endpoint_check()
            now = time.monotonic()
            if previous is not None:
                max_gap = max(max_gap,now-previous)
                if now-previous>.05:
                    raise TimeoutError("Servo deadline missed")
            send(pair)
            previous = now
            count += 1
            # Slow down after jitter instead of bursting overdue setpoints.
            due = max(due+1/HZ,now+.008)
            if now-last_report>=.15:
                self.link.report("servo",waypoint=index,progress=min(1.,(count-1)/total),
                                 errors=errors,elapsed=now-start)
                last_report = now
            if count<=total:
                index,pair = next(frames)
                continue
            ok = velocity<.035 and all(dp<=.004 and dr<=.015 for dp,dr in errors.values())
            stable = (stable or now) if ok else None
            if stable is not None and now-stable>=.25:
                return dict(errors=errors,tcp=actual,elapsed=now-start,pairs_sent=count,
                            max_gap_s=max_gap,waypoints=len(spans))


def run_servo(node, req):
    from geometry_msgs.msg import PoseStamped
    from mos_sdk_msgs.srv import SetControlMode
    from rclpy.serialization import serialize_message
    import fcntl
    link = Link()
    link.report("validating")
    mon = ServoMonitor(node,req,link)
    mon.mode = 2
    pubs = {}
    check = req.get("check_only") is True
    if not check and (req.get("execute") is not True or not req.get("allow_mode_switch")):
        raise PermissionError("Explicit servo execution and mode switch required")
    with open("/tmp/af_left_joint_action.lock","a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            wheel = obs_read(node,{"op":"obs_wheel"})
            if not wheel.get("valid") or any(wheel.get(k) is None or not abs(wheel[k])<.01
                    for k in ("vx_m_s","vy_m_s","yaw_rate_rad_s")):
                raise RuntimeError("Need stationary chassis feedback")
            mon.subscribe()
            original,_ = mon.ready()
            mon.endpoints(pubs)
            client = node.create_client(SetControlMode,"/sdk/set_control_mode")
            try:
                if not client.wait_for_service(timeout_sec=1.):
                    raise RuntimeError("Mode service unavailable")
            finally:
                node.destroy_client(client)
            start,_ = mon.feedback(original)
            spans,total = servo_segments(req["plan"],start)
            if total/HZ>=req["timeout"]:
                raise ValueError("Trajectory exceeds timeout")
            if check:
                sizes = []
                for _,goal,_ in spans:
                    link.poll()
                    ts = node.get_clock().now().to_msg()
                    sizes.append([len(serialize_message(servo_message(goal[s],ts))) for s in ARMS])
                return dict(state="checked",executed=False,mode=original,required_mode=2,
                            serialized=sizes,ticks=total,duration_s=total/HZ,start=start)
            for s,topic in SERVO_TOPICS.items():
                pubs[s] = node.create_publisher(PoseStamped,topic,1)
            if mon.ready()[0]!=original:
                raise RuntimeError("Control mode changed")
            mon.endpoints(pubs)
            link.report("dispatching",mode=2)
            def send(pair):
                ts = node.get_clock().now().to_msg()
                messages = [servo_message(pair[s],ts) for s in ARMS]
                for s,msg in zip(ARMS,messages):
                    pubs[s].publish(msg)
            try:
                mon.switch()
                actual,v = mon.wait_mode(2)
                if v>=.035 or any(pose_error(start[s],actual[s])[0]>.004 or
                                 pose_error(start[s],actual[s])[1]>.015 for s in ARMS):
                    raise RuntimeError("Start changed on servo entry")
                result = mon.stream(spans,total,req["timeout"],send,lambda:mon.endpoints(pubs))
            except Exception as exc:
                # Stop advancing references. Only return to planning after observed standstill.
                until = time.monotonic()+1.6
                stable = None
                while time.monotonic()<until:
                    mon.spin()
                    if not mon.fresh() or mon.msgs["s"].control_mode!=2:
                        stable = None
                        continue
                    _,v = mon.feedback(2)
                    stable = (stable or time.monotonic()) if v<.035 else None
                    if stable and time.monotonic()-stable>.25:
                        mon.endpoints(pubs)
                        mon.restore(original)
                        state = "cancelled" if isinstance(exc,UserCancel) else "failed"
                        return dict(state=state,held=True,message=str(exc),executed=True)
                return dict(state="unknown",message="Servo stop not confirmed: "+str(exc))
            actual = mon.restore(original)
            errors = {s:pose_error(actual[s],spans[-1][1][s]) for s in ARMS}
            if any(dp>.004 or dr>.015 for dp,dr in errors.values()):
                return dict(state="failed",message="TCP changed on mode restore",errors=errors,
                            tcp=actual,executed=True,target_reached=False,restored_mode=original)
            result.update(tcp=actual,errors=errors)
            return dict(result,state="succeeded",target_reached=True,executed=True,restored_mode=original)
        finally:
            for pub in pubs.values():
                node.destroy_publisher(pub)
            for sub in mon.subs:
                node.destroy_subscription(sub)

