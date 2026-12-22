"""Read-only MOS observation contracts, no ROS or physical device required."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
from unittest import TestCase
from unittest.mock import patch
import math
import os
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from galaxea_r1pro import RobotProfile, R1ProSDK
from galaxea_r1pro.galaxea_r1pro_0.backends import mos_geometry as geo, mos_backend
from galaxea_r1pro.galaxea_r1pro_0.transport import mos_observe
from galaxea_r1pro_0.service.ability_service import R1ProAbilityService

CFG=Path(__file__).resolve().parents[4]/"mos_sdk/src/galaxea_r1pro/configs/mos2-real.json"
I=[0.,0.,0.,1.]
MOUNT=dict(source="live",body=dict(xyz=[0,0,-1],rpy=[0,0,0],axis=[0,0,-1]),
           head_camera=dict(xyz=[0,0,0],rpy=[0,0,0]),
           body_camera=dict(xyz=[.1,0,0],rpy=[0,0,0]))


class GeometryTest(TestCase):
    def setUp(self):
        self.map=dict(available=True,frame_id='map',child_frame_id='base_link',stamp=12.,
                      position=[1.,2.,0.],orientation=Rotation.from_euler("z",math.pi/2).as_quat().tolist())
        self.head=dict(position=[0.,0.,.5],orientation=I,stamp=12.)
        self.raw=dict(names=['body_joint'],positions=[.4],joint_stamp_ns=12000000000)
        client=self.enterContext(patch.object(mos_backend,"MosClient")).return_value
        def read(op,**kw):
            if op=="obs_map":return self.map
            if op=="obs_frames":
                return dict(frames={k:self.head for k in kw['frames']},mount=MOUNT,raw=self.raw,now=12.1)
            raise AssertionError(op)
        client.request.side_effect=read
        self.sdk=self.enterContext(R1ProSDK.open(RobotProfile.load(CFG)))
        self.service=R1ProAbilityService("robot_observation",self.sdk)

    def point(self,src,dst,p):
        return self.service.invoke("get_robot_state",dict(observation="transform",
            source_frame=src,target_frame=dst,point=p))["observations"][0]["data"]["point"]

    def test_pan_tilt_changes_d457(self):
        np.testing.assert_allclose(self.point("BODY_CAMERA","body_link",[0,0,1]),[.1,0,1.5])
        self.head["orientation"]=Rotation.from_euler("zy",[.3,.6]).as_quat().tolist()
        point=self.point("BODY_CAMERA","body_link",[0,0,1])
        expected=Rotation.from_euler("zy",[.3,.6]).apply([.1,0,1])+[0,0,.5]
        np.testing.assert_allclose(point,expected)
        np.testing.assert_allclose(self.point("body_link","BODY_CAMERA",point),[0,0,1],atol=1e-12)

    def test_map_base_and_pose(self):
        loc=self.sdk.sensors.get_localization().output['data']
        self.assertAlmostEqual(loc["yaw_deg"],90.)
        np.testing.assert_allclose(self.point("base_link","map",[1,0,0]),[1,3,0],atol=1e-12)
        np.testing.assert_allclose(self.point("body_link","map",[0,0,0]),[1,2,1.4])
        p=self.sdk.state.get_transform("base_link","map",input_pose=dict(position=[1,0,0],orientation=I))
        np.testing.assert_allclose(p["pose"]["orientation"],self.map["orientation"])

    def test_lift(self):
        self.raw["positions"]=[.25]
        np.testing.assert_allclose(self.point("base_link","body_link",[0,0,0]),[0,0,-1.25])

    def test_missing_map_is_not_origin(self):
        self.map=dict(available=False,reason="localization offline")
        self.assertFalse(self.sdk.sensors.get_localization_status()["available"])
        with self.assertRaisesRegex(RuntimeError,"offline"):
            self.point("body_link","map",[0,0,0])
        with self.assertRaises(RuntimeError):self.sdk.sensors.get_localization()

    def test_bad_input(self):
        with self.assertRaises(ValueError):self.point("unknown","base_link",[1,2,3])
        with self.assertRaises(ValueError):self.point("BODY_CAMERA","body_link",[1,2,float('nan')])
        with self.assertRaises(ValueError):self.sdk.state.get_transform("base_link","map",stamp_ns=20)
        with self.assertRaises(RuntimeError):self.sdk.state.get_transform("left_tcp","body",max_age_s=.01)
        self.map["stamp"]=1.
        with self.assertRaises(RuntimeError):self.point("body_link","map",[0,0,0])

    def test_rgbd_artifacts_and_two_times(self):
        def image(fmt,pixels,ns):
            import base64
            return dict(encoding=fmt,pixels=base64.b64encode(pixels.tobytes()),
                        height=1,width=2,step=pixels.nbytes,stamp=ns/1e9,stamp_ns=ns,frame=fmt,big=False)
        raw=np.array([[0,4289]],dtype=np.uint16)
        frames=[image("rgb8",np.zeros((1,2,3),np.uint8),12000000000),image("16UC1",raw,12001000000)]
        data=dict(images=frames,head=[self.head,dict(self.head,position=[.01,0,.5],stamp=12.001)],
                  mount=MOUNT,intrinsics={s:dict(width=2,height=1) for s in ("rgb","depth")})
        with TemporaryDirectory() as root, patch.dict(os.environ,SEMANTIC_ABILITY_ARTIFACT_ROOT=root), \
                patch.object(self.sdk._backend.client,'request',return_value=data):
            items=self.service.invoke("capture_rgbd",dict(sensor_id="BODY_CAMERA"))["observations"]
            self.assertEqual([x["name"] for x in items],["rgb","depth"])
            self.assertEqual(items[0]["camera_info"]["frame_skew_ms"],1.)
            self.assertAlmostEqual(items[0]["camera_info"]["extrinsics"]["depth"]["position"][0],.11)
            result=cv2.imread(str(Path(root)/items[1]["value"]["exchange_path"]),cv2.IMREAD_UNCHANGED)
            np.testing.assert_array_equal(result,raw)
            frames[1]["stamp_ns"]+=60000000
            with self.assertRaises(ValueError):self.sdk.sensors.capture_rgbd("BODY_CAMERA")

    def test_force_validity_is_per_arm(self):
        s=dict(status_stamp=1.,age_s=.01,real_fk_valid=True,force_enabled=True,left_valid=True,right_valid=False,
               raw_wrench={"left":[0.]*6,"right":[0.]*6},compensated={"left":[1.]*6,"right":None})
        with patch.object(self.sdk._backend.client,'request',return_value=s):
            r=self.sdk.sensors.get_force_status()
            self.assertEqual(r["left"]["wrench"],[1.]*6)
            self.assertIsNone(r["right"]["wrench"])
            with self.assertRaises(RuntimeError):self.sdk.sensors.get_force_data()
            s["force_enabled"]=False
            self.assertFalse(self.sdk.sensors.get_force_status()["left"]["valid"])

    def test_reject_wrong_center(self):
        self.map['child_frame_id']='lidar_front'
        with self.assertRaises(ValueError):geo.map_pose(self.map)

    def test_missing_plan_errors_are_null(self):
        plan=NS(sequence=5,finished=True,reference_finished=True,error_code=0,plan_cmd_reject_code=0,
                target_reached=True,feedback_valid=True,feedback_age_s=.002,
                joint_error_rad=.001,position_error_m=float("nan"),rotation_error_rad=float("nan"))
        f=NS(valid=False,sensor_wrench=[0]*6)
        status=NS(plan_status=plan,is_planning_completed=True,force_status=NS(enabled=False,left=f,right=f),
                  wrench_status=NS(**{k:[1.,2.,3.,4.] for k in ("fx","fy","fz","mx","my","mz")}))
        raw=mos_observe.obs_status(status)
        self.assertIsNone(raw["plan"]["position_error_m"])
        self.assertEqual(raw["raw_wrench"]["right"],[2.]*6)
        self.assertIsNone(raw["compensated"]["right"])
