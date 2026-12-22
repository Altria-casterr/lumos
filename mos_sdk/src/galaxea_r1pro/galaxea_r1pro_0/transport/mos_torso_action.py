"""P20 lift planning and single-target ROS transport. Also streamed to Jetson."""
import math
import time

if __name__ != "__main__":
    from .mos_link import Link, UserCancel
    from .mos_lift_geometry import LIFT_MODEL

HEIGHT_TOPIC = "/sdk/body/height_cmd"
LIFT_FIELDS = {"set_body_height": "height", "move_body_height": "delta_height"}


def lift_number(v):
    if type(v) not in (float, int) or not math.isfinite(v):
        raise ValueError("Expected finite lift parameter")
    return float(v)


def lift_request(task, data):
    field = LIFT_FIELDS[task]
    extra = data.keys() - {field, "speed_rate", "tol", "timeout", "execute", "preview", "invocation_id"}
    if field == "height":
        extra.discard("skip_if_stable")
        if type(data.get("skip_if_stable", False)) is not bool:
            raise ValueError("skip_if_stable must be boolean")
    if extra or field not in data or ("execute" in data and "preview" in data):
        raise ValueError(f"Expected {field}, unsupported or conflicting parameters: {extra}")
    value = lift_number(data[field])
    speed = lift_number(data.get("speed_rate", .3))
    tol = lift_number(data.get("tol", .005))
    timeout = lift_number(data.get("timeout", 15.))
    if not 0 < speed <= 1 or not 0 < tol <= .799 or timeout <= 0:
        raise ValueError("Expected 0 < speed_rate <= 1, positive tol (m) and timeout (s)")
    if field == "height" and not -.3 <= value <= .499:
        raise ValueError("height outside [-0.3, 0.499] m")
    return dict(plan=dict(kind="torso", task=task, value=value, speed_rate=speed),
                tol=tol, timeout=timeout,
                skip_if_stable=data.get("skip_if_stable", False))


def lift_clearance(q, start, goal):
    # Arms stay fixed in body_link. Minimize sphere distance analytically
    # over the entire vertical segment, including its interior.
    import numpy as np
    model = LIFT_MODEL
    low, high = sorted((start, goal))
    gap = math.inf
    for chain in model["chains"]:
        t = np.eye(4)
        for name, origin, axis, spheres in chain:
            angle = lift_number(q[name])
            x, y, z = axis
            skew = np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
            t = t @ origin
            t[:3,:3] = t[:3,:3] @ (np.eye(3)+math.sin(angle)*skew+(1-math.cos(angle))*(skew@skew))
            for offset, radius, hand in spheres:
                p = (t @ [*offset,1])[:3] - model["mount"]
                if hand and goal < start and goal < .45 and p[2] < .15:
                    raise ValueError("Low hanging gripper: check posture before lowering below 0.45 m")
                gap = min(gap, p[2]+low-radius-model["ground"])
                for center, r in model["base"]:
                    d = p-center
                    d[2] += min(high,max(low,-d[2]))
                    gap = min(gap, np.linalg.norm(d)-radius-r)
    if not math.isfinite(gap) or gap <= .01:
        raise ValueError(f"Insufficient modeled arm clearance: {gap:.4f} m")
    return float(gap)


def measured_lift(raw):
    if raw["names"].count("body_joint") != 1:
        raise RuntimeError("Missing or ambiguous body_joint")
    return lift_number(raw["positions"][raw["names"].index("body_joint")])


def lift_plan(plan, raw):
    start = measured_lift(raw)
    target = plan["value"] if plan["task"] == "set_body_height" else start+plan["value"]
    if not -.3 <= target <= .499:
        raise ValueError(f"Resolved height {target} outside [-0.3, 0.499] m")
    q = dict(zip(raw["names"],raw["positions"],strict=True))
    if abs(lift_number(raw["body_height"])-start) > .005:
        raise RuntimeError("Lift feedback mismatch")
    return dict(initial_height=start,target_height=target,speed_rate=plan["speed_rate"],
                clearance_m=lift_clearance(q,start,target))


def lift_ready(raw):
    if (raw["stopped"] or raw["soft_stop_state"] or raw["collision_detected"]
            or raw["communication_timeouts"] or not raw["motor_errors"] or any(raw["motor_errors"])
            or not raw["real_fk_valid"] or not raw["stationary"]
            or not -.05 <= raw["age_s"] < .25):
        raise RuntimeError("Robot not stationary, invalid status or stale feedback")


def check_publishers(publishers, local, own_count, conflict, pending=None):
    def label(e):
        name = e.node_namespace.rstrip("/") + "/" + e.node_name
        return name + "@" + bytes(e.endpoint_gid).hex()
    same = [e for e in publishers if e.node_name == local]
    # ROS may expose a DDS endpoint before its ROS node metadata arrives.
    # Only the initial discovery loop can wait. Never accept a replacement GID.
    unknown = [e for e in publishers if e.node_name == "_NODE_NAME_UNKNOWN_"]
    others = [e for e in publishers if e.node_name not in ("mos_power_interface", local)
              and (pending is None or e.node_name != "_NODE_NAME_UNKNOWN_")]
    if not (conflict or others or len(same) > own_count):
        if pending is None:
            return True
        pending.difference_update(bytes(e.endpoint_gid).hex() for e in publishers
                                  if e.node_name in ("mos_power_interface", local))
        pending.update(bytes(e.endpoint_gid).hex() for e in unknown)
        return not pending
    reason = "unexpected_message" if conflict else ("foreign_node" if others else "duplicate_node")
    # Humble on MOS delivers only the message, not the sender identity.
    suspects = [] if conflict else (others or same)
    raise RuntimeError(f"Competing lift publisher: {reason} topic={HEIGHT_TOPIC} "
                       f"source={','.join(map(label, suspects)) or 'unknown'} "
                       f"local={local} endpoints={','.join(map(label, publishers)) or 'none'}")


def stable_lift(node, req, raw, link, connected):
    # Inside the same lock and publisher monitor as dispatch. No command on uncertainty.
    samples = []
    start = time.monotonic()
    while True:
        link.poll()
        if not connected():
            raise RuntimeError("Lift subscriber unavailable")
        lift_ready(raw)
        info = lift_plan(req["plan"], raw)
        h = info["initial_height"]
        error = abs(h - info["target_height"])
        if error > req["tol"]:
            raise RuntimeError("Lift left tolerance during stability check")
        now = time.monotonic()
        stamp = raw["joint_stamp_ns"]
        if not -.05 <= time.time() - stamp / 1e9 < .25:
            raise RuntimeError("Stale lift joint feedback")
        if samples and stamp < samples[-1][1]:
            raise RuntimeError("Lift feedback timestamp regressed")
        if not samples or stamp > samples[-1][1]:
            samples.append((now, stamp, h))
        if now - start > min(1., req["timeout"]):
            raise RuntimeError("Lift stability not confirmed")
        samples = [item for item in samples if now - item[0] <= .45]
        span = samples[-1][0] - samples[0][0]
        levels = [item[2] for item in samples]
        if (len(levels) >= 3 and span >= .18 and
                samples[-1][1] - samples[0][1] >= 180000000 and max(levels)-min(levels) <= .0005):
            link.poll()
            if not connected() or not -.05 <= time.time()-raw["status_stamp"] < .25:
                raise RuntimeError("Lift feedback expired or subscriber unavailable")
            return dict(state="succeeded", executed=False, target_reached=True,
                        skipped=True, skip_reason="stable_in_tolerance", actual_height=h,
                        error=error, stable_samples=len(levels), stable_span_s=span, **info)
        raw = read(node, dict(op="snapshot", arm_feedback=True))


def run_torso(node, req):
    import fcntl
    from std_msgs.msg import Float64MultiArray
    from rclpy.serialization import serialize_message
    check = req.get("check_only") is True
    if not check and req.get("execute") is not True:
        raise PermissionError("Explicit execution required")
    link = Link()
    link.report("validating")
    pub = None
    conflict = []
    echoes = []

    def observe(msg):
        data = list(msg.data)
        if data in echoes:
            echoes.remove(data)
        else:
            if not conflict:
                conflict.append(True)

    def publish(cmd):
        echoes.append(list(cmd.data))
        pub.publish(cmd)

    def connected(pending=None):
        endpoints = node.get_subscriptions_info_by_topic(HEIGHT_TOPIC)
        publishers = node.get_publishers_info_by_topic(HEIGHT_TOPIC)
        if not check_publishers(publishers, node.get_name(), int(pub is not None), conflict, pending):
            return False
        return (any(e.node_name=="mos_sdk_interface" and e.topic_type=="std_msgs/msg/Float64MultiArray"
                    for e in endpoints) and (pub is None or pub.get_subscription_count()>=2))

    def message(h):
        return Float64MultiArray(data=[float(h),req["plan"]["speed_rate"]])

    with open("/tmp/af_left_joint_action.lock","a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX | fcntl.LOCK_NB)
        sub = node.create_subscription(Float64MultiArray,HEIGHT_TOPIC,observe,qos_profile_sensor_data)
        try:
            if not check:
                pub = node.create_publisher(Float64MultiArray,HEIGHT_TOPIC,1)
            ready_at = time.monotonic()+.35
            deadline = ready_at+3
            pending = set()
            while True:
                link.poll()
                if time.monotonic() >= deadline:
                    if pending:
                        raise TimeoutError(f"Competing lift publisher: unresolved_node topic={HEIGHT_TOPIC} "
                                           f"pending_gids={','.join(sorted(pending))}")
                    raise TimeoutError("Missing MOS lift subscriber or heartbeat")
                # Poll for real conflicts even during the initial 350 ms settling period.
                ready = connected(pending)
                if ready and link.received and ready_at <= time.monotonic() < deadline:
                    break
                rclpy.spin_once(node,timeout_sec=.03)
            wheel = obs_read(node,{"op":"obs_wheel"})
            if not wheel.get("valid") or any(abs(lift_number(wheel[k]))>.01 for k in (
                    "vx_m_s","vy_m_s","yaw_rate_rad_s")):
                raise RuntimeError("Need fresh stationary chassis feedback")
            raw = read(node,dict(op="snapshot",arm_feedback=True))
            lift_ready(raw)
            info = lift_plan(req["plan"],raw)
            cmd = message(info["target_height"])
            size = len(serialize_message(cmd))
            if not connected():
                raise RuntimeError("Lift subscriber unavailable")
            if check:
                return dict(state="checked",executed=False,serialized_bytes=size,**info)
            if not connected() or time.time()-raw["status_stamp"]>.3:
                raise RuntimeError("Lift baseline expired or subscriber unavailable")
            link.poll()
            if req.get("skip_if_stable") and abs(info["initial_height"]-info["target_height"]) <= req["tol"]:
                return stable_lift(node, req, raw, link, connected)
            link.report("dispatching",**info)
            publish(cmd)
            return watch_lift(node,req,info,link,lambda h:publish(message(h)), connected)
        except UserCancel:
            return dict(state="cancelled",executed=False)
        finally:
            node.destroy_subscription(sub)
            if pub is not None:
                node.destroy_publisher(pub)


def watch_lift(node, req, info, link, hold, connected):
    start = time.monotonic()
    deadline = start+req["timeout"]
    target = info["target_height"]
    initial = info["initial_height"]
    reason = None
    history = []
    stamp_ns = 0
    last = 0.
    try:
        while True:
            raw = read(node,dict(op="snapshot",arm_feedback=True,diagnostics=True))
            now = time.monotonic()
            if (raw["stopped"] or raw["soft_stop_state"] or raw["collision_detected"]
                    or raw["communication_timeouts"] or not raw["motor_errors"] or any(raw["motor_errors"])
                    or not -.05 <= raw["age_s"] < .25 or not connected()):
                raise RuntimeError("Invalid lift feedback or controller fault")
            h = measured_lift(raw)
            error = abs(h-target)
            if reason is None:
                try:
                    link.poll()
                    if now >= deadline:
                        reason = "timeout"
                    elif now-last >= .1:
                        link.report("lifting",actual_height=h,error=error,
                                    progress=1-error/max(abs(target-initial),1e-9),**info)
                        last = now
                except (UserCancel, OSError) as exc:
                    reason = str(exc) or "cancel"
                if reason:
                    if not -.3 <= h <= .499:
                        raise RuntimeError("Cannot request hold outside lift range")
                    hold(h)
                    target = h
                    deadline = now+2.
                    history.clear()
                    stamp_ns = raw["joint_stamp_ns"]
                    continue
            elif now >= deadline:
                raise RuntimeError("Hold not confirmed")
            if raw["joint_stamp_ns"] <= stamp_ns:
                continue
            stamp_ns = raw["joint_stamp_ns"]
            if abs(h-target) <= (min(.002,req["tol"]) if reason else req["tol"]):
                history.append((now,h))
                history = [(t,v) for t,v in history if now-t <= .45]
            else:
                history.clear()
            levels = [v for _,v in history]
            if (len(levels)>=3 and now-history[0][0]>=(.35 if reason else .18) and max(levels)-min(levels)<=.0005):
                state = "succeeded" if not reason else ("failed" if reason=="timeout" else "cancelled")
                return dict(state=state,executed=True,actual_height=h,error=abs(h-info["target_height"]),
                            target_reached=not reason,held=bool(reason),message=reason or "Reached",
                            elapsed=now-start,**info)
    except Exception as exc:
        return dict(state="unknown",executed=True,message=f"Verify lift on site: {exc}",**info)

