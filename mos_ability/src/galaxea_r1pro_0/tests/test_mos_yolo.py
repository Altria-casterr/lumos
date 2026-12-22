from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from galaxea_r1pro import R1ProSDK
from galaxea_r1pro_0.abilities.yolo_detect.yolo_client import DetectedObject
from galaxea_r1pro_0.service.ability_service import R1ProAbilityService
from galaxea_r1pro_0.utils.utils_yolo import YoloUtils


def pair(ns=1000000000, x=1., focal=100.):
    info = dict(sensor_id="BODY_CAMERA", camera_model="D457", intrinsics={}, extrinsics={},
                depth_scale_m=.001, depth_registered_to_rgb=True)
    frames = []
    for stream, stamp in (("rgb", ns), ("depth", ns+1000000)):
        m = np.eye(4)
        m[0, 3] = x
        info["extrinsics"][stream] = dict(matrix=m.tolist(), source_frame="body_camera_link",
                                          target_frame="body_link", stamp_ns=stamp)
        info["intrinsics"][stream] = dict(width=20, height=20, cx=9.5, cy=9.5, coeffs=[0]*5,
                                          fx=focal if stream=="rgb" else 90., fy=focal)
        color = stream == "rgb"
        frames.append(SimpleNamespace(
            sensor_id="BODY_CAMERA", frame_id="body_color" if color else "body_depth",
            data=np.zeros((20,20,3),np.uint8) if color else np.full((20,20),1000,np.uint16),
            encoding="rgb8" if color else "16UC1",
            metadata=dict(camera_info=info, stream=stream, stamp_ns=stamp)))
    return frames


@pytest.fixture
def service():
    sdk = SimpleNamespace(profile=SimpleNamespace(options={"robot_type":"lumos_mos2"}),
                          sensors=Mock(), state=Mock())
    sdk.sensors.capture_rgbd.return_value = pair()
    s = R1ProAbilityService("yolo_detect", sdk, cameras={"BODY_CAMERA":{"fx":-1, "depth_scale":99}})
    client = Mock()
    client.segment_image.return_value = [DetectedObject(1, "gray_box", .99, [0,0,20,20], np.ones((20,20),bool))]
    s.handler._client = Mock(return_value=client)
    return s


def test_mos_each_frame_uses_its_own_optics_and_pose(service):
    sensor = service.sdk.sensors
    sensor.capture_rgbd.side_effect = [pair(), pair(2000000000, 2., 200.)]
    for i in (1,2):
        result = service.invoke("generate_point_cloud", {})["result"]["result"]
        assert result["intrinsics"]["fx"] == i*100.
        assert result["stamp_ns"] == i*1000000000
        assert result["robot_frame"] == "body_link"
        np.testing.assert_allclose(result["objects"][0]["center_robot"], [i,0.,1.], atol=.002)
    assert sensor.capture_rgbd.call_count == 2
    sensor.capture_rgbd.assert_called_with("BODY_CAMERA")
    sensor.capture_rgb.assert_not_called()
    sensor.capture_depth.assert_not_called()
    service.sdk.state.get_transform.assert_not_called()


def test_unknown_driver_keeps_2d_but_blocks_3d(service):
    info = service.sdk.sensors.capture_rgbd.return_value[0].metadata["camera_info"]
    info.update(depth_registered_to_rgb=None, depth_scale_m=None)
    r = service.invoke("yolo_detect", {"sensor_id":"head_camera","include_masks":False})["result"]["result"]
    assert r["sensor_id"] == "BODY_CAMERA"
    assert r["metadata"]["camera_info"] == info
    assert r["objects"][0]["has_mask"]
    with pytest.raises(ValueError, match="深度配准"):
        service.handler.segment_with_geometry({})


@pytest.mark.parametrize("key", ["camera_intrinsics","camera_extrinsics","transform_camera_to_robot","fx","depth_scale"])
def test_static_calibration_cannot_override_mos(service, key):
    with pytest.raises(ValueError, match="实时标定"):
        service.handler.segment({key:1})
    service.sdk.sensors.capture_rgbd.assert_not_called()


@pytest.mark.parametrize("issue", ["missing","stamp","width","focal","transform","frames"])
def test_bad_camera_info_fails_before_inference(service, issue):
    rgb, depth = service.sdk.sensors.capture_rgbd.return_value
    info = rgb.metadata["camera_info"]
    if issue=="missing": rgb.metadata.pop("camera_info")
    if issue=="stamp": depth.metadata["stamp_ns"] += 1
    if issue=="width": info["intrinsics"]["rgb"]["width"] = 10
    if issue=="focal": info["intrinsics"]["rgb"]["fx"] = 0
    if issue=="transform": info["extrinsics"]["rgb"]["matrix"][0][0] = -1.
    if issue=="frames": info["extrinsics"]["depth"]["target_frame"] = "base_link"
    with pytest.raises(ValueError):
        service.handler.segment_with_geometry({})
    service.handler._client.assert_not_called()


def test_distortion_and_output_frame(service):
    info = service.sdk.sensors.capture_rgbd.return_value[0].metadata["camera_info"]
    info["intrinsics"]["rgb"]["coeffs"][0] = .2
    m = np.eye(4)
    m[2,3] = .3
    tf = service.sdk.state.get_transform
    tf.return_value = dict(source_frame="body_link", target_frame="left_tcp",
                           stamp_ns=1000000000, matrix=m.tolist())
    *_, geo = service.handler.segment_with_geometry(dict(robot_frame="left_tcp"))
    tf.assert_called_once_with("body_link", "left_tcp", stamp_ns=1000000000)
    np.testing.assert_allclose(geo.matrix[:3,3],[1,0,.3])
    x, _ = YoloUtils.normalized_pixels(np.array([19]), np.array([9.5]), geo.intrinsics)
    assert 0 < x[0] < .095


def test_no_detector_in_sdk():
    sdk = R1ProSDK(SimpleNamespace(options={}), Mock())
    assert not hasattr(sdk,"vision") and not hasattr(sdk,"yolo_detect")
    assert callable(sdk.sensors.capture_rgbd)
