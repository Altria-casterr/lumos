"""Frame-bound D457 calibration for live MOS observations."""
import numpy as np

from .camera_geometry import CameraGeometry, GEOMETRY_KEYS, frame_name, read_intrinsics


def prepare_mos(data):
    static = set(GEOMETRY_KEYS).union(("fx", "fy", "cx", "cy", "depth_scale", "base_frame"))
    overrides = sorted(k for k in static if data.get(k) is not None)
    if overrides:
        raise ValueError("MOS 使用采集帧的实时标定，不能覆盖 " + ", ".join(overrides))
    sensor = data.get("sensor_id") or "BODY_CAMERA"
    if sensor not in ("body", "body_camera", "BODY_CAMERA", "body_camera_link", "head_camera"):
        raise ValueError("MOS YOLO 需要带实时标定的 BODY_CAMERA")
    if frame_name(data.get("camera_frame")) not in ("", "body_camera_link"):
        raise ValueError("D457 使用 body_camera_link")
    return dict(data, sensor_id="BODY_CAMERA")


def _matrix(tf, ns, source, target):
    if (tf.get("stamp_ns") != ns or tf.get("source_frame") != source
            or tf.get("target_frame") != target):
        raise ValueError("MOS 外参的时间戳或坐标系与采集帧不符")
    m = np.asarray(tf.get("matrix"), dtype=float)
    if (m.shape != (4, 4) or not np.isfinite(m).all()
            or not np.allclose(m[3], [0, 0, 0, 1])
            or not np.allclose(m[:3, :3].T @ m[:3, :3], np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(m[:3, :3]), 1)):
        raise ValueError("MOS 外参不是有效的刚体变换")
    return m


def frame_geometry(sdk, data, rgb, depth, *, geometry):
    info = rgb.metadata.get("camera_info") or {}
    if (info.get("sensor_id") != "BODY_CAMERA" or info.get("camera_model") != "D457"
            or depth.metadata.get("camera_info") != info):
        raise ValueError("缺少同一对 D457 图像的 camera_info")
    camera = "body_camera_link"
    times, optics, matrices = {}, {}, {}
    for stream, frame in (("rgb", rgb), ("depth", depth)):
        ns = frame.metadata.get("stamp_ns")
        if (frame.sensor_id != "BODY_CAMERA" or frame.metadata.get("stream") != stream
                or type(ns) is not int or ns <= 0):
            raise ValueError("MOS 帧来源或时间戳无效")
        times[stream] = ns
        k = info.get("intrinsics", {}).get(stream, {})
        if (k.get("height"), k.get("width")) != frame.data.shape[:2]:
            raise ValueError("MOS 内参与采集帧分辨率不符")
        values = read_intrinsics(k)
        coeffs = np.asarray(k.get("coeffs"), dtype=float)
        if coeffs.shape != (5,) or not np.isfinite(coeffs).all():
            raise ValueError("D457 畸变系数无效")
        tf = info.get("extrinsics", {}).get(stream, {})
        matrices[stream] = _matrix(tf, ns, camera, "body_link")
        optics[stream] = dict(values, coeffs=coeffs.tolist())
    if abs(times["rgb"] - times["depth"]) > 50_000_000:
        raise ValueError("MOS RGB-D 时间差超过 50 ms")
    if not geometry:
        return None
    scale = info.get("depth_scale_m")
    if (info.get("depth_registered_to_rgb") is not True or depth.encoding != "16UC1"
            or type(scale) not in (float, int) or not np.isfinite(scale) or scale <= 0):
        raise ValueError("未确认 D457 深度配准或深度单位，不能生成点云")
    target = frame_name(data.get("robot_frame")) or "body_link"
    stamp = times["rgb"]
    transform = matrices["rgb"]
    if target != "body_link":
        tf = sdk.state.get_transform("body_link", target, stamp_ns=stamp)
        transform = _matrix(tf, stamp, "body_link", target) @ transform
    return CameraGeometry(optics["rgb"], scale, camera, target, transform,
                          "mos.capture_rgbd", stamp)
