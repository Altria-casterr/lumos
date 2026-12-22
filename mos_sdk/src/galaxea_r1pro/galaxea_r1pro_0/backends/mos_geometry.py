"""MOS real transforms. T_target_source acts on column vectors in metres."""
from math import atan2, degrees
import numpy as np
from scipy.spatial.transform import Rotation
from .mos_targets import number, pose


def body_camera(name):
    return name in ("body","body_camera","BODY_CAMERA","body_camera_link")


def canonical(name):
    if not isinstance(name,str):
        raise ValueError("Expected a frame name")
    name=name.lstrip("/").removeprefix("real_robot/").removeprefix("mos_sdk/")
    name={"body":"body_link","BODY_CAMERA":"body_camera_link","body_camera":"body_camera_link",
          "base":"base_link","left_arm":"left_camera_link","right_arm":"right_camera_link"}.get(name,name)
    if name not in {"body_link","base_link","body_camera_link","head_camera_link","head_pitch_link",
                    "left_tcp","right_tcp","left_camera_link","right_camera_link","map"}:
        raise ValueError("Unsupported physical frame: "+name)
    return name


def matrix(t):
    xyz=t["position"]
    q=t.get("orientation",t.get("orientation_xyzw"))
    if isinstance(xyz,dict):xyz=[xyz[k] for k in "xyz"]
    if isinstance(q,dict):q=[q[k] for k in "xyzw"]
    value=pose(xyz,q)
    result=np.eye(4)
    result[:3,:3]=Rotation.from_quat(value["orientation"]).as_matrix()
    result[:3,3]=value["position"]
    return result


def describe(m):
    if not np.isfinite(m).all():
        raise ValueError("Nonfinite transform")
    return dict(position=m[:3,3].tolist(),orientation=Rotation.from_matrix(m[:3,:3]).as_quat().tolist(),
                matrix=m.tolist())


def mount(spec, displacement=0.):
    rot=Rotation.from_euler("xyz",spec["rpy"])
    m=np.eye(4)
    m[:3,:3]=rot.as_matrix()
    m[:3,3]=spec["xyz"]
    if "axis" in spec:
        m[:3,3]+=rot.apply(spec["axis"])*number(displacement)
    if not np.isfinite(m).all():raise ValueError("Invalid URDF transform")
    return m


def camera_mount(head,cal):
    pitch=matrix(head) @ np.linalg.inv(mount(cal["head_camera"]))
    return pitch, pitch @ mount(cal["body_camera"])


# P20 GMSL CCameraMgr::creatHandle sets D2C=1 for device_type=2.
# realsense_camera_align.h specifies D457 Z16 in 0.001 m units.
_P20_D457_BUILD = "ef428b622a7640c034e2497ed7d967557063ffc26e60e4756a96be557dbba026"


def camera_info(data):
    images=data["images"]
    if images and (len(images)!=2 or len(data["head"])!=2):
        raise ValueError("Incomplete D457 pair")
    extrinsics={}
    for i,head in enumerate(data["head"]):
        _,cam=camera_mount(head,data["mount"])
        label=("rgb","depth")[i] if images else "current"
        transform=dict(describe(cam),source_frame="body_camera_link",target_frame="body_link",stamp=head["stamp"])
        if images:
            img=images[i]
            k=data["intrinsics"][label]
            if (img["height"],img["width"])!=(k["height"],k["width"]):
                raise ValueError("Image and D457 intrinsic resolutions do not match")
            transform["stamp_ns"]=img["stamp_ns"]
        extrinsics[label]=transform
    verified = data.get("sensor_build") == _P20_D457_BUILD and (
        not images or images[1].get("encoding") == "16UC1")
    return dict(sensor_id="BODY_CAMERA",camera_model="D457",intrinsics=data["intrinsics"],
                extrinsics=extrinsics,mount_source=data["mount"]["source"],
                tf_source="real_robot/mos_sdk/head_camera_link",
                frame_skew_ms=abs(images[0]["stamp_ns"]-images[1]["stamp_ns"])/1e6 if images else None,
                sensor_build=data.get("sensor_build"),
                depth_registered_to_rgb=True if verified else None,
                depth_scale_m=0.001 if verified else None)


def map_pose(raw):
    if not raw["available"]:
        return dict(raw, localization_available=False)
    if raw["frame_id"]!="map" or raw["child_frame_id"]!="base_link":
        raise ValueError("Expected map -> base_link")
    m=matrix(raw)
    x,y,z=m[:3,3].tolist()
    yaw=atan2(m[1,0],m[0,0])
    return dict(raw, x=x, y=y, z=z, yaw_rad=yaw, yaw_deg=degrees(yaw),
                orientation_xyzw=describe(m)["orientation"], localization_available=True,
                position_global=dict(x=x,y=y,z=z), orientation_global=dict(yaw=degrees(yaw)))


def transform(client,source,target,*,point=None,input_pose=None,timeout=1.,max_age_s=None,stamp_ns=None):
    src,dst=canonical(source),canonical(target)
    required={src,dst}
    if stamp_ns is not None and (type(stamp_ns)!=int or stamp_ns<=0):
        raise ValueError("Expected a positive integer ROS timestamp (ns)")
    if stamp_ns is not None and required.intersection({"base_link","map"}):
        raise ValueError("Historical base and map transforms require historical lift and localization data")
    if point is not None and input_pose is not None:
        raise ValueError("Choose a point or a pose")
    fk=required-{"body_link","base_link","map","body_camera_link","head_pitch_link"}
    if required.intersection({"body_camera_link","head_pitch_link"}):fk.add("head_camera_link")
    loc=None
    if "map" in required:
        loc=map_pose(client.request("obs_map",timeout=min(3.,number(timeout))))
        if not loc["available"]:raise RuntimeError(loc["reason"])
    sample=client.request("obs_frames",frames=sorted(fk),ns=stamp_ns or 0)
    raw=sample["raw"]
    ns=stamp_ns or raw["joint_stamp_ns"]
    t=ns/1e9
    if max_age_s is not None and (number(max_age_s)<=0 or sample["now"]-t>max_age_s):
        raise RuntimeError("Stale transform")
    tf={"body_link":np.eye(4)}
    tf.update({name:matrix(v) for name,v in sample["frames"].items()})
    cal=sample["mount"]
    if "head_camera_link" in tf:
        tf["head_pitch_link"],tf["body_camera_link"]=camera_mount(sample["frames"]["head_camera_link"],cal)
    if required.intersection({"base_link","map"}):
        height=raw["positions"][raw["names"].index("body_joint")]
        tf["base_link"]=mount(cal["body"],height)
    if loc:
        if abs(loc["stamp"]-t)>.2 or (max_age_s is not None and sample["now"]-loc["stamp"]>max_age_s):
            raise RuntimeError("Localization and robot feedback are not synchronized")
        tf["map"]=tf["base_link"] @ np.linalg.inv(matrix(loc))
    result=np.linalg.inv(tf[dst]) @ tf[src]
    out=dict(describe(result),source_frame=src,target_frame=dst,stamp=t,stamp_ns=ns)
    if loc:out["map_stamp"]=loc["stamp"]
    if point is not None:
        if len(point)!=3:raise ValueError("Expected xyz in metres")
        out["point"]=(result @ [*(number(x) for x in point),1.])[:3].tolist()
    if input_pose is not None:out["pose"]=describe(result @ matrix(input_pose))
    return out
