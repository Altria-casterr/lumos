"""Read-only observation extensions executed inside the robot's ROS container."""
import math
import hashlib
import os
import time
import xml.etree.ElementTree as ET

def obs_sensor_build():
    # Image messages omit D2C and Z16 scale. Identify the vendor build separately
    # from the optics and pose, which must always be queried for each capture.
    try:
        with open("/opt/lumos/lib/libmos_sensor.so", "rb") as library:
            return hashlib.sha256(library.read()).hexdigest()
    except OSError:
        return None

def obs_call(node, cls, name, **fields):
    client = node.create_client(cls, name)
    try:
        if not client.wait_for_service(timeout_sec=1.):
            raise RuntimeError("Missing service " + name)
        f = client.call_async(cls.Request(**fields))
        rclpy.spin_until_future_complete(node, f, timeout_sec=1.5)
        if not f.done():
            raise TimeoutError(name)
        response = f.result()
        if not response.success:
            raise RuntimeError(name + ": " + response.message)
        return response
    finally:
        node.destroy_client(client)


def obs_intrinsics(node, depth):
    from mos_sensor2_msgs.srv import GetCameraIntrinsics
    k = obs_call(node, GetCameraIntrinsics, "/mos_sensor/camera/get_intrinsics",
                 camera_id="body_camera", is_depth=depth)
    coeffs = list(map(float,k.coeffs))
    if (min(k.width,k.height,k.fx,k.fy)<=0 or len(coeffs)!=5 or
            not all(map(math.isfinite,[k.fx,k.fy,k.cx,k.cy]+coeffs))):
        raise ValueError("Invalid D457 calibration")
    return dict(width=k.width, height=k.height, fx=k.fx, fy=k.fy, cx=k.cx, cy=k.cy,
                coeffs=coeffs, K=[[k.fx,0.,k.cx],[0.,k.fy,k.cy],[0.,0.,1.]])


def obs_mount():
    # These two frames are different children of the moving pitch link.
    path="/opt/lumos/config/arm_controller/mos_p20_calibrated.urdf"
    model=ET.parse(path).getroot()
    result={"source":path}
    for name,parent,child in (("body_camera","head_pitch_link","body_camera_link"),
                              ("head_camera","head_pitch_link","head_camera_link"),
                              ("body","body_link","base_link")):
        joint=model.find("joint[@name='%s_joint']" % name)
        if (joint is None or joint.find("parent").get("link")!=parent or
                joint.find("child").get("link")!=child or
                joint.get("type")!=("prismatic" if name=="body" else "fixed")):
            raise ValueError("Unexpected P20 frame tree: "+name)
        origin=joint.find("origin")
        result[name]={key:list(map(float,origin.get(key).split())) for key in ("xyz","rpy")}
        if name=="body":
            result[name]["axis"]=list(map(float,joint.find("axis").get("xyz").split()))
    return result


def obs_transform(node, frame, ns):
    from mos_sdk_msgs.srv import LookupTransform
    if ns==0:
        return lookup_pose(node,"body_link",frame)
    r=obs_call(node,LookupTransform,"/sdk/lookup_transform",
               source_frame="real_robot/mos_sdk/"+frame,target_frame="real_robot/body_link",
               timestamp_ns=ns,timeout_sec=.15)
    v,q=r.transform.translation,r.transform.rotation
    return dict(position=[v.x,v.y,v.z], orientation=[q.x,q.y,q.z,q.w], stamp=ns/1e9)


def obs_localization(node, timeout):
    from nav_msgs.msg import Odometry
    from rclpy.qos import QoSProfile, DurabilityPolicy
    topic="/center_localization"
    def unavailable(reason):
        return dict(available=False,reason=reason,topic=topic,stamp=time.time())
    deadline=time.monotonic()+timeout
    while not node.count_publishers(topic):
        if time.monotonic()>=deadline:
            return unavailable("No /center_localization publisher")
        rclpy.spin_once(node,timeout_sec=.04)
    try:
        from mos_nav_interface.msg import ModuleStatus
    except ImportError:
        return unavailable("Missing mos_nav_interface ModuleStatus")
    msgs={}
    def status(m):
        if m.module_name=="global_localization":
            msgs["status"]=m
    subscriptions=[]
    try:
        subscriptions.append(node.create_subscription(Odometry,topic,lambda m:msgs.update(pose=m),qos_profile_sensor_data))
        qos=QoSProfile(depth=20,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subscriptions.append(node.create_subscription(ModuleStatus,"/module_status",status,qos))
        last_err=None
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.035)
            if len(msgs)!=2:continue
            m,s=msgs["pose"],msgs["status"]
            if s.state not in (ModuleStatus.STATE_READY,ModuleStatus.STATE_RUNNING) or s.level!=ModuleStatus.LEVEL_OK or s.error_code:
                last_err="Localization not ready: "+s.message
                continue
            if m.header.frame_id.strip("/")!="map" or m.child_frame_id.strip("/")!="base_link":
                return unavailable("Expected map -> base_link")
            if not -.03<=time.time()-stamp(m)<.5:continue
            p,q=m.pose.pose.position,m.pose.pose.orientation
            return dict(available=True,topic=topic,frame_id="map",child_frame_id="base_link",
                        stamp=stamp(m),position=[p.x,p.y,p.z],orientation=[q.x,q.y,q.z,q.w],
                        module_state=s.state)
        return unavailable(last_err or "Missing fresh map pose or global_localization status")
    finally:
        for sub in subscriptions:node.destroy_subscription(sub)


def obs_force(s):
    fields = ("fx", "fy", "fz", "mx", "my", "mz")
    values = [getattr(s.wrench_status, k) for k in fields]
    buses = {}
    for i, bus in enumerate(("bus1", "bus2", "bus3", "bus_chassis")):
        complete = all(len(a) > i and math.isfinite(a[i]) for a in values)
        buses[bus] = [float(a[i]) for a in values] if complete else None
    compensated = {}
    for side in ("left", "right"):
        arm = getattr(s.force_status, side)
        a = list(map(float, arm.sensor_wrench))
        valid = s.force_status.enabled and arm.valid and len(a) == 6 and all(map(math.isfinite, a))
        compensated[side] = a if valid else None
    return dict(raw_buses=buses, raw_wrench=dict(left=buses["bus1"], right=buses["bus2"]),
                compensated=compensated, force_enabled=s.force_status.enabled,
                left_valid=s.force_status.left.valid, right_valid=s.force_status.right.valid)


def obs_force_sample(s):
    data = obs_force(s)
    t = s.header.stamp
    data.update(status_stamp=stamp(s), status_stamp_ns=t.sec*1000000000+t.nanosec,
                age_s=time.time()-stamp(s), real_fk_valid=s.real_fk_valid,
                communication_timeouts=s.motor_status.communication_consecutive_timeout_count)
    return data


def obs_calibration():
    path = "/opt/lumos/config/mos_sdk/sensor_compensation.yaml"
    return dict(path=path, present=os.path.isfile(path), readable=os.access(path, os.R_OK))


def obs_force_series(node, count):
    if type(count) is not int or not 2 <= count <= 300:
        raise ValueError("Expected 2 to 300 force samples")
    frames = []
    def receive(s):
        data = obs_force_sample(s)
        if not -.03 <= data["age_s"] <= .2:
            return
        if frames and data["status_stamp_ns"] <= frames[-1]["status_stamp_ns"]:
            return
        frames.append(data)
    sub = node.create_subscription(RobotStatus, STATUS, receive, qos_profile_sensor_data)
    try:
        end = time.monotonic() + 2 + count / 50
        while len(frames) < count and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        if len(frames) < count:
            raise TimeoutError(f"Only {len(frames)}/{count} fresh /sdk/status samples")
        return dict(samples=frames, calibration=obs_calibration())
    finally:
        node.destroy_subscription(sub)


def obs_status(s):
    p=s.plan_status
    plan={k:getattr(p,k) for k in ("sequence","finished","reference_finished","error_code",
          "plan_cmd_reject_code","target_reached","feedback_valid","feedback_age_s",
          "joint_error_rad","position_error_m","rotation_error_rad")}
    for k,v in plan.items():
        if isinstance(v,float) and not math.isfinite(v):plan[k]=None
    return dict(plan=plan, planning_completed=s.is_planning_completed, **obs_force(s))


def obs_read(node, req):
    kind=req["op"]
    if kind == "obs_arm_feedback":
        sample = read(node, dict(op="snapshot", arm_feedback=True))
        if not sample["real_fk_valid"]:
            raise RuntimeError("Measured arm FK unavailable")
        sample["calibration"] = obs_calibration()
        sample["tcp"] = {s: obs_transform(node, s+"_tcp", sample["status_stamp_ns"])
                         for s in ("left", "right")}
        sample["age_s"] = time.time() - sample["status_stamp"]
        if not -.03 <= sample["age_s"] <= .2:
            raise RuntimeError("Stale arm feedback after TF lookup")
        return sample
    if kind == "obs_force_series":
        return obs_force_series(node, req["count"])
    if kind=="obs_map":
        return obs_localization(node,min(3.,max(.05,float(req.get("timeout",.7)))))
    if kind=="obs_wheel":
        from mos_sdk_msgs.msg import WheelTwist
        msgs=[]
        sub=node.create_subscription(WheelTwist,"/sdk/chassis/wheel_twist",msgs.append,qos_profile_sensor_data)
        try:
            end=time.monotonic()+.65
            while time.monotonic()<end:
                rclpy.spin_once(node,timeout_sec=.03)
                if msgs and -.03<=time.time()-stamp(msgs[-1])<.3:
                    m=msgs[-1]
                    def finite(v):return float(v) if math.isfinite(v) else None
                    return dict(available=True,stamp=stamp(m),frame_id=m.header.frame_id,
                                valid=m.valid,linear_valid=m.linear_valid,yaw_valid=m.yaw_valid,
                                full_twist_valid=m.full_twist_valid,valid_wheel_count=m.valid_wheel_count,
                                vx_m_s=finite(m.twist.linear.x) if m.linear_valid else None,
                                vy_m_s=finite(m.twist.linear.y) if m.linear_valid else None,
                                yaw_rate_rad_s=finite(m.twist.angular.z) if m.yaw_valid else None)
            return dict(available=False,reason="No fresh wheel twist")
        finally:node.destroy_subscription(sub)
    if kind=="obs_frames":
        raw=read(node,dict(op="snapshot"))
        if not raw["real_fk_valid"]:raise RuntimeError("Invalid real FK")
        ns=int(req.get("ns",0)) or raw["joint_stamp_ns"]
        if ns>time.time_ns()+30000000:
            raise ValueError("Transform timestamp is in the future")
        frames={}
        for frame in req["frames"]:
            if frame not in ("head_camera_link","left_tcp","right_tcp","left_camera_link","right_camera_link"):
                raise ValueError("Unrecognized real FK frame")
            frames[frame]=obs_transform(node,frame,ns)
        return dict(frames=frames,mount=obs_mount(),raw=raw,now=time.time())
    if kind=="obs_camera":
        intrinsics={k:obs_intrinsics(node,k=="depth") for k in ("rgb","depth")}
        images=[]
        if req.get("pair"):
            images=read(node,dict(op="rgbd",topics=["/camera/body_color","/camera/body_depth"]))
        raw=read(node,dict(op="snapshot"))
        if not raw["real_fk_valid"]:raise RuntimeError("No real FK")
        stamps=[m["stamp_ns"] for m in images] if images else [0]
        frames=[obs_transform(node,"head_camera_link",t) for t in stamps]
        return dict(images=images,intrinsics=intrinsics,head=frames,mount=obs_mount(),raw=raw,
                    sensor_build=obs_sensor_build())
    raise ValueError("Unknown observation")
