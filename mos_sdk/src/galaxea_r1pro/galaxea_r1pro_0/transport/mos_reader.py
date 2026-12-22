"""Runs on Jetson via SSH stdin. No controller, command publisher or disk install."""
import base64
import json
import math
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Image
from mos_sdk_msgs.msg import RobotStatus

JOINTS = '/real_robot/joint_states'
STATUS = '/sdk/status'


def stamp(msg):
    t = msg.header.stamp
    return t.sec + t.nanosec / 1e9


def pack_image(msg):
    return dict(stamp=stamp(msg), frame=msg.header.frame_id,
                stamp_ns=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec, encoding=msg.encoding,
                width=msg.width, height=msg.height, step=msg.step, big=bool(msg.is_bigendian),
                pixels=base64.b64encode(bytes(msg.data)).decode('ascii'))


def lookup_pose(node, target, source):
    """Query the bridge's measured FK only. Never fall back to planned poses."""
    from mos_sdk_msgs.srv import LookupCurrentTransform
    client = node.create_client(LookupCurrentTransform, '/sdk/lookup_current_transform')
    try:
        if not client.wait_for_service(timeout_sec=1.5):
            raise TimeoutError('Missing /sdk/lookup_current_transform')
        req = LookupCurrentTransform.Request(target_frame=target, source_frame=source, use_real=True)
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=1.5)
        if not future.done():
            raise TimeoutError('Live FK timeout')
        result = future.result()
        if not result.success:
            raise RuntimeError(f'{target} <- {source}: {result.message}')
        t = result.transform.translation
        q = result.transform.rotation
        return dict(position=[t.x,t.y,t.z], orientation=[q.x,q.y,q.z,q.w],
                    frame=target, source=source, stamp=time.time())
    finally:
        node.destroy_client(client)


def preview_message(plan):
    """Construct and serialize the exact vendor message without a ROS publisher."""
    from rclpy.serialization import serialize_message
    from std_msgs.msg import Float64
    kind = plan['kind']
    if kind == 'gripper':
        return {side: len(serialize_message(Float64(data=float(close))))
                for side, close in plan['close_ratio'].items()}
    msg = arm_goal(plan)
    return {kind: len(serialize_message(msg))}


def arm_goal(plan):
    from mos_sdk_msgs.action import JointPlan, CartesianPlan
    kind = plan["kind"]
    if kind == 'joint':
        msg = JointPlan.Goal()
        msg.target_positions = [float(x) for x in plan['positions_rad']]
    elif kind == 'cartesian':
        msg = CartesianPlan.Goal()
        for side in ('left', 'right'):
            pose = getattr(msg, side + '_target')
            p = plan['targets'][side]
            pose.position.x, pose.position.y, pose.position.z = map(float, p['position'])
            q = pose.orientation
            q.x, q.y, q.z, q.w = map(float, p['orientation'])
    else:
        raise ValueError('Unsupported goal type')
    msg.speed_rate = float(plan['speed_rate'])
    return msg



def read(node, request):
    op = request['op']
    if op == "snapshot" and request.get("include_map") and node.count_publishers("/center_localization"):
        loc = obs_localization(node, .45)
        return dict(read(node, {"op":"snapshot"}), localization=loc)
    if op.startswith('obs_') and 'obs_read' in globals():
        return obs_read(node, request)
    if op == "servo" and "run_servo" in globals():
        return run_servo(node, request)
    if op == "torso" and "run_torso" in globals():
        return run_torso(node, request)
    if op == "navigation" and "run_navigation" in globals():
        return run_navigation(node, request)
    if op == "gripper" and "run_gripper" in globals():
        return run_gripper(node, request)
    if op == "arm" and "run_arm" in globals():
        return run_arm(node, request)
    if op == "left_step" and "run_left_step" in globals():
        return run_left_step(node, request)
    if op == "right_step" and "run_right_step" in globals():
        return run_right_step(node, request)
    if op == 'lookup':
        return lookup_pose(node, request['target'], request['source'])
    if op == 'preview':
        return preview_message(request['plan'])
    if op == 'topics':
        return dict(node.get_topic_names_and_types())
    if op in ('image', 'rgbd'):
        topics = [request['topic']] if op == 'image' else request['topics']
        if not all(t.startswith('/camera/') for t in topics):
            raise ValueError('Expected /camera/ topics')
        needed = {t: Image for t in topics}
    else:
        needed = {'joints': {JOINTS: JointState, STATUS: RobotStatus}, 'status': {STATUS: RobotStatus},
                  'snapshot': {JOINTS: JointState, STATUS: RobotStatus}}[op]
    messages = {}
    subscriptions = []
    try:
        for topic, kind in needed.items():
            def receive(msg, key=topic):
                # Compare header time with the robot clock, never the WSL clock.
                if -0.1 <= time.time() - stamp(msg) <= 1.0:
                    messages[key] = msg
            subscriptions.append(node.create_subscription(kind, topic, receive, qos_profile_sensor_data))
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if len(messages) == len(needed):
                times = [stamp(msg) for msg in messages.values()]
                skew_limit = .02 if request.get("arm_feedback") else (.05 if op == "rgbd" else .2)
                if max(times) - min(times) <= skew_limit and time.time() - min(times) <= 1:
                    break
        else:
            missing = set(needed).difference(messages)
            if not missing:
                raise TimeoutError(f"ROS timestamps unsynchronized, skew={max(times)-min(times):.4f}s")
            raise TimeoutError('No fresh synchronized ROS data: ' + ', '.join(sorted(missing)))
        if op == 'rgbd':
            return [pack_image(messages[t]) for t in topics]
        if op == 'image':
            return pack_image(messages[request['topic']])
        data = {}
        if JOINTS in messages:
            j = messages[JOINTS]
            data.update(stamp=stamp(j), names=list(j.name), positions=list(j.position))
        if STATUS in messages:
            s = messages[STATUS]
            errors = list(s.motor_status.error_code)
            data.update(motor_errors=errors, soft_stop_state=int(s.soft_stop_state),
                        collision_detected=s.collision_status.detected,
                        communication_timeouts=s.motor_status.communication_consecutive_timeout_count)
            if not request.get("diagnostics") and JOINTS in messages and (not errors or any(errors)):
                raise RuntimeError(f'Missing or faulty motor status: {errors}')
            if not request.get('diagnostics') and JOINTS in messages and s.motor_status.communication_consecutive_timeout_count:
                raise RuntimeError('MOS reports motor communication timeouts')
            data.update(mode=int(s.control_mode), stopped=s.is_emergency_stopped,
                        body_height=s.body_height, status_stamp=stamp(s))
            data["sequence"] = int(s.plan_status.sequence)
            if JOINTS in messages:
                data["stationary"] = bool(s.is_planning_completed and s.plan_status.finished
                    and len(j.velocity) == len(j.name) and len(j.velocity) >= 14
                    and all(abs(v) < .035 for v in j.velocity))
            if "obs_status" in globals():
                data.update(obs_status(s))
                data["status_stamp_ns"] = s.header.stamp.sec*1000000000 + s.header.stamp.nanosec
                data["age_s"] = time.time() - stamp(s)
                if op == "status":
                    data["calibration"] = obs_calibration()
                if JOINTS in messages:
                    data["efforts"] = [v if math.isfinite(v) else None for v in j.effort]
                    data["velocities"] = [v if math.isfinite(v) else None for v in j.velocity]
                    data["joint_stamp_ns"] = j.header.stamp.sec*1000000000+j.header.stamp.nanosec
            force = s.force_status
            data.update(force_enabled=force.enabled, left_valid=force.left.valid,
                        right_valid=force.right.valid, real_fk_valid=s.real_fk_valid)
            if force.enabled and force.left.valid and force.right.valid:
                pair = [list(force.left.sensor_wrench), list(force.right.sensor_wrench)]
                if all(len(v) == 6 and all(map(math.isfinite, v)) for v in pair):
                    data["wrench"] = pair
        return data
    finally:
        for sub in subscriptions:
            node.destroy_subscription(sub)


def main():
    rclpy.init()
    node = rclpy.create_node('af_mos_observer', enable_rosout=False, start_parameter_services=False)
    try:
        print('{"ready":true}', flush=True)
        for line in sys.stdin:
            try:
                result = read(node, json.loads(line))
                response = json.dumps({'data': result}, allow_nan=False)
            except Exception as exc:
                response = json.dumps({'error': str(exc)})
            print(response, flush=True)
            if "run_servo" in globals() or "run_torso" in globals() or "run_navigation" in globals() or "run_arm" in globals() or "run_gripper" in globals():
                break  # one goal per session, don't parse heartbeat bytes as requests
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
