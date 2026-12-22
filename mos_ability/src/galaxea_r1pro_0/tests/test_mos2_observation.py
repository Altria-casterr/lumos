"""Offline tests. No SSH, ROS graph, or motor access."""
import base64
import json
import unittest
from unittest.mock import patch
from galaxea_r1pro import R1ProSDK, RobotProfile
from galaxea_r1pro.galaxea_r1pro_0.backends.mos_backend import ARM
from galaxea_r1pro_0.service.ability_service import R1ProAbilityService


class MosObservationTest(unittest.TestCase):
    def setUp(self):
        profile = RobotProfile.from_mapping(dict(robot_id="mos-test", backend="real",
            firmware_profile="fixture", options={"robot_type":"lumos_mos2",
            "camera_topics":{"left_arm":{"rgb8":"/camera/left_arm_color","32FC1":"/camera/left_arm_depth"}}}))
        mock = patch("galaxea_r1pro.galaxea_r1pro_0.backends.mos_backend.MosClient")
        self.client = mock.start().return_value
        self.addCleanup(mock.stop)
        self.sdk = R1ProSDK.open(profile, "RobotObservation.Demo")
        self.addCleanup(self.sdk.close)
        self.service = R1ProAbilityService("robot_observation", self.sdk)
        names = [f"{side}_{name}_joint" for side in ("left","right") for name in ARM]
        self.raw = dict(names=names[::-1], positions=list(range(14))[::-1],
                        mode=0, stamp=1700000000, stopped=False, body_height=.4)
        self.client.request.return_value = self.raw

    def test_joint_order(self):
        r = self.service.invoke("get_sensors_state", {"observation":"joint_state_right"})
        self.assertEqual(r["observations"][0]["data"], list(range(7,14)))

    def test_snapshot(self):
        r = self.service.invoke("get_robot_state", {"semantic_flag":True})
        json.dumps(r)
        obs = r["observations"][0]
        self.assertEqual(obs["source"], "lumos-mos2")
        self.assertIsNone(obs["value"]["base_pose"])
        self.assertEqual(obs["value"]["joints"]["positions_rad"], tuple(range(14)))

    def test_invalid_feedback(self):
        self.raw["positions"][9] = float("nan")
        with self.assertRaises(ValueError):
            self.service.invoke("get_robot_state", {"observation":"snapshot"})
        self.client.request.side_effect = RuntimeError("stale")
        with self.assertRaisesRegex(RuntimeError, "stale"):
            self.service.invoke("get_sensors_state", {"observation":"joint_state_left"})

    def test_no_write(self):
        with self.assertRaises(NotImplementedError):
            self.sdk._backend.start_command("joint_control","test",{})
        self.client.request.assert_not_called()

    def test_images(self):
        data = dict(stamp=1700000000,frame="optical",height=1,width=1,step=4,
                    encoding="rgb8",big=False,pixels=base64.b64encode(bytes([1,2,3,0])))
        self.client.request.return_value = data
        self.assertEqual(self.sdk.sensors.capture_rgb("left_arm").data.tolist(), [[[3,2,1]]])
        data.update(encoding="16UC1",big=True)
        frame = self.sdk.sensors.capture_depth("left_arm")
        self.assertEqual(frame.encoding, "16UC1")
        self.assertEqual(frame.data.tolist(), [[258]])

    def test_force_and_height(self):
        with self.assertRaises(RuntimeError):
            self.sdk.sensors.get_force_data()
        self.raw.update(force_enabled=True, left_valid=True, right_valid=True, real_fk_valid=True,
                        age_s=.01, compensated={"left":[1.]*6, "right":[2.]*6})
        self.assertEqual(self.sdk.sensors.get_force_data().output["data"]["right_arm"]["force_z"],2.)
        self.assertEqual(self.sdk.state.get_torso_status().output["data"]["body_height_m"],.4)

    def test_pair_rejects_skew(self):
        self.client.request.return_value = [{"stamp":1.0}, {"stamp":1.2}]
        with self.assertRaisesRegex(ValueError, "Out-of-sync"):
            self.sdk.sensors.capture_rgbd("left_arm")
