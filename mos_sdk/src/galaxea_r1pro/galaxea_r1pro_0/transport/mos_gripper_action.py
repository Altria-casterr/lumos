"""MOS Float64 gripper targets. One publish per side, measured feedback only."""
import fcntl
import time

if __name__ != "__main__":
    from .mos_link import Link, UserCancel
    from ..backends.mos_targets import number, opening


class OpeningTracker:
    def __init__(self, req):
        plan = req["plan"]
        self.sides = plan["selected"]
        ratios = plan["close_ratio"]
        if (plan["kind"] != "gripper" or self.sides not in (["left"], ["right"], ["left", "right"])
                or set(self.sides) != set(ratios) or any(not 0 <= number(r) <= 1 for r in ratios.values())):
            raise ValueError("Invalid gripper targets")
        self.cal = req["calibration"]
        self.tol = number(req["tol"])
        self.timeout = number(req["timeout"])
        self.period = number(req["loop_period"])
        if not 0 <= self.tol < 100 or self.timeout <= 0 or self.period <= 0:
            raise ValueError("Invalid gripper timing or tolerance")
        self.targets = {s: round(100*(1-ratios[s]), 12) for s in self.sides}
        self.last = None
        self.values = {}
        self.history = {s: [] for s in self.sides}

    def observe(self, raw, sent=None):
        if (raw["stopped"] or raw["soft_stop_state"] or raw["collision_detected"]
                or not raw["motor_errors"] or any(raw["motor_errors"]) or raw["communication_timeouts"]):
            raise RuntimeError("MOS stop, collision or motor fault")
        ts = number(raw["stamp"])
        if self.last is not None and ts <= self.last:
            return False
        self.last = ts
        fresh = sent is not None and ts > sent
        for side in self.sides:
            angle, actual = opening(raw, side, self.cal)
            error = round(abs(actual - self.targets[side]), 12)
            hist = self.history[side]
            if not fresh or error > self.tol:
                hist.clear()
            else:
                hist.append((ts,actual))
                while hist and ts - hist[0][0] > .35:
                    hist.pop(0)
            levels = [v for _, v in hist]
            stable = (len(hist) >= 3 and ts - hist[0][0] >= .10 and max(levels)-min(levels) <= 1.)
            self.values[side] = dict(target_percent=self.targets[side], opening_percent=actual,
                                     position_rad=angle, error_percent=error, reached=stable, stamp=ts)
        return all(v["reached"] for v in self.values.values())


def run_gripper(node, request):
    from std_msgs.msg import Float64
    link = Link()
    link.report("validating")
    tracker = OpeningTracker(request)
    check = request.get("check_only") is True
    if not check and request.get("execute") is not True:
        raise PermissionError("Explicit dispatch required")
    topics = {s: "/sdk/gripper/"+s+"_cmd" for s in tracker.sides}
    pubs, published = {}, []
    attempted = False
    started = time.monotonic()

    def result(state, message="", **extra):
        return dict(state=state, message=message, published=published, grippers=tracker.values,
                    executed=True if published else (None if attempted else False),
                    target_reached=state=="succeeded", elapsed=time.monotonic()-started, **extra)

    def snapshot():
        link.poll()
        raw = read(node, {"op":"snapshot"})
        link.poll()
        now = time.time()
        if not all(-.03 <= now-raw[key] < .2 for key in ("stamp","status_stamp")):
            raise RuntimeError("Stale MOS feedback")
        return raw

    def connected():
        for side, topic in topics.items():
            endpoints = node.get_subscriptions_info_by_topic(topic)
            if not any(e.node_name=="mos_sdk_interface" and e.topic_type=="std_msgs/msg/Float64"
                       for e in endpoints):
                return False
            if node.count_publishers(topic) > int(side in pubs):
                raise RuntimeError("Another publisher on " + topic)
            if side in pubs and not pubs[side].get_subscription_count():
                return False
        return True

    with open("/tmp/af_left_joint_action.lock","a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            messages = {s:Float64(data=float(request["plan"]["close_ratio"][s])) for s in topics}
            if not check:
                for s, topic in topics.items():
                    pubs[s] = node.create_publisher(Float64,topic,1)
            while True:
                link.poll()
                if connected() and link.received:
                    break
                if time.monotonic()-started > 3.:
                    raise TimeoutError("Missing MOS gripper subscriber or heartbeat")
                rclpy.spin_once(node,timeout_sec=.02)
            raw = snapshot()
            tracker.observe(raw)
            if not raw["stationary"]:
                raise RuntimeError("Wait for stationary robot before gripper control")
            if check:
                return result("checked", topics=topics, serialized=preview_message(request["plan"]))
            if not connected():
                raise RuntimeError("MOS gripper subscriber disconnected")
            link.poll()
            link.report("dispatching", grippers=tracker.values)
            started = time.monotonic()
            for side in tracker.sides:
                link.poll()
                attempted = True
                pubs[side].publish(messages[side])
                published.append(side)
            sent = time.time()
            next_report = started
            while time.monotonic()-started < tracker.timeout:
                raw = snapshot()
                if not connected():
                    raise RuntimeError("MOS gripper subscriber disconnected")
                reached = tracker.observe(raw, sent)
                now = time.monotonic()
                if now-started > tracker.timeout:
                    break
                if reached:
                    return result("succeeded")
                if now >= next_report:
                    link.report("tracking", published=published, grippers=tracker.values, elapsed=now-started)
                    next_report = now+tracker.period
                time.sleep(.025)
            return result("failed", "Opening not confirmed before timeout. Target may still be active")
        except UserCancel:
            if not attempted:
                return result("cancelled", "Cancelled before publishing")
            return result("unknown", "Monitoring interrupted. MOS topic has no confirmed physical stop")
        except Exception as exc:
            return result("unknown" if attempted else "failed", str(exc))
        finally:
            for pub in pubs.values():
                node.destroy_publisher(pub)
