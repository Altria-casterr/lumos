"""Exercise the real Ability registry with a transport stub. No hardware access."""
from pathlib import Path
from unittest import TestCase
from unittest.mock import patch
from galaxea_r1pro import R1ProSDK, RobotProfile
from galaxea_r1pro.galaxea_r1pro_0.backends.mos_targets import arm_names
from galaxea_r1pro_0.service.ability_service import R1ProAbilityService

POINT = dict(target_x=.2, target_y=.25, target_z=.1, x=0.,y=0.,z=0.,w=1.)
LEFT = [.1,.1,0.,-.4,0.,0.,0.]
RIGHT = [.2,-.2,0.,-.3,0.,0.,0.]


class TargetTest(TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[4]/"mos_sdk/src/galaxea_r1pro/configs/mos2-real.json"
        profile = RobotProfile.load(path)
        mock = patch("galaxea_r1pro.galaxea_r1pro_0.backends.mos_backend.MosClient")
        client = mock.start().return_value
        self.addCleanup(mock.stop)
        self.calls = []
        self.joints = dict(stamp=1700000000, names=arm_names('left')+arm_names('right')+
                           ['left_gripper_joint','right_gripper_joint'], positions=LEFT+RIGHT+[-.3,1.2])

        def request(op, **data):
            self.calls.append(op)
            if op == 'preview':
                return {'size':124}
            if op in ('joints','snapshot'):
                return dict(self.joints,stopped=False,mode=3)
            if op == 'status':
                return dict(real_fk_valid=True,motor_errors=[0]*27,communication_timeouts=0)
            if op == 'lookup':
                self.assertEqual(data['target'], 'body_link')
                self.assertIn(data['source'], ('left_tcp','right_tcp'))
                return dict(stamp=1700000000, position=[.2,-.2,.1],orientation=[0.,0.,0.,1.])
            self.fail(op)
        client.request.side_effect = request
        self.sdk = R1ProSDK.open(profile)
        self.addCleanup(self.sdk.close)

    def check(self, role, task, **data):
        result = R1ProAbilityService(role,self.sdk).invoke(task, dict(data,preview=True))
        self.assertFalse(result["executed"])
        self.assertTrue(result["preview"])
        return result["plan"]

    def test_single_joint_holds_other(self):
        p=self.check("joint_control","control_single_arm_joint",semantic_flag=True,
                     arm_side="right",position_m=RIGHT)
        self.assertEqual(p["positions_rad"], LEFT+RIGHT)

    def test_both_reordered(self):
        p=self.check("joint_control","control_both_arms_joint",
                     left_positions=LEFT[::-1],left_joint_names=arm_names('left')[::-1],
                     right_positions=RIGHT,right_joint_names=arm_names('right'))
        self.assertEqual(p["positions_rad"], LEFT+RIGHT)
        self.assertEqual(self.calls,['preview'])

    def test_invalid_joint(self):
        for q in (LEFT[:6], [float('inf')]*7, [float('nan')]*7):
            with self.assertRaises(ValueError):
                self.check("joint_control","control_single_arm_joint",semantic_flag=True, position_m=q)
        self.assertNotIn("preview", self.calls)

    def test_preview_serializes_without_deciding_reachability(self):
        q = [4.] + LEFT[1:]
        plan = self.check("joint_control", "control_single_arm_joint",
                          arm_side="left", semantic_flag=True, position_m=q)
        self.assertEqual(plan["positions_rad"], q + RIGHT)

    def test_single_tcp(self):
        p=self.check("joint_eef_pose_control","control_single_arm",frame_id="body_link",_target_pose=POINT)
        self.assertEqual(p["targets"]["right"]["position"],[.2,-.2,.1])
        self.assertEqual(p["targets"]["left"]["position"],[.2,.25,.1])

    def test_both_tcp(self):
        p=self.check("joint_eef_pose_control","control_both_arm",left_frame_id="body_link",
                     right_frame_id="body_link",left_target_pose=POINT,right_target_pose=dict(POINT,target_y=-.2))
        self.assertEqual(p["targets"]["right"]["orientation"],[0,0,0,1])
        self.assertEqual(self.calls,['preview'])

    def test_wrong_frame_or_quaternion(self):
        for frame, pt in [("torso_link4",POINT),("body_link",dict(POINT,w=0))]:
            with self.assertRaises(ValueError):
                self.check("joint_eef_pose_control","control_single_arm",frame_id=frame,_target_pose=pt)

    def test_gripper_open_percent(self):
        p=self.check("gripper_controller","HandleSingleGripper",hand="right",position=25.)
        self.assertEqual(p["close_ratio"],{"right":.75})
        p=self.check("gripper_controller","HandleBothGripper",left_position=100,right_position=0)
        self.assertEqual(p["close_ratio"],{"left":0.,"right":1.})

    def test_feedback(self):
        service=R1ProAbilityService("robot_observation",self.sdk)
        for side, opening in [('left',80.),('right',20.)]:
            def observe(name):
                result=service.invoke("get_sensors_state",dict(observation=name+'_'+side))
                return result['observations'][0]['data']
            self.assertAlmostEqual(observe("gripper_state"), opening)
            self.assertEqual(observe("ee_pose")["header"]["frame_id"],"body_link")

    def test_bad_gripper(self):
        for data in (dict(position=-1),dict(position=101),dict(position=40,effort=.1)):
            with self.assertRaises(ValueError):
                self.check("gripper_controller","HandleSingleGripper",**data)
        self.joints["positions"][-2]=1.2
        with self.assertRaises(ValueError):
            self.sdk.sensors.get_gripper_state('left')

    def test_no_live_execution(self):
        with self.assertRaises(NotImplementedError):
            R1ProAbilityService("joint_control",self.sdk).invoke("control_both_arms_joint",
                dict(semantic_flag=True,left_positions=LEFT,right_positions=RIGHT))
        self.assertEqual(self.calls,[])

