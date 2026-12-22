"""No robot or ROS installation required. Exercise the real SDK and task registry."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest import TestCase
from unittest.mock import patch
from threading import Event
import sys
import time

from galaxea_r1pro import R1ProSDK, RobotProfile, CommandStatus
from galaxea_r1pro.galaxea_r1pro_0.backends import mos_backend, mos_commands
from galaxea_r1pro.galaxea_r1pro_0.backends.mos_targets import arm_names
from galaxea_r1pro.galaxea_r1pro_0.transport import mos_arm_action as arm
from galaxea_r1pro_0.service.ability_service import R1ProAbilityService

LEFT = [0., .1, 0., -1., 0., 0., 0.]
RIGHT = [0., -.1, 0., -1., 0., 0., 0.]
TCP = {s: dict(position=[.6,y,-.35],orientation=[0.,0.,0.,1.])
       for s,y in (("left",.3),("right",-.3))}
POSE = dict(target_x=.62,target_y=.3,target_z=-.35,x=0.,y=0.,z=0.,w=1.)
JOINT = "control_single_arm_joint"
TASK = dict(arm_side="left", semantic_flag=True, position_m=LEFT, execute=True, invocation_id="test")
CFG = Path(__file__).resolve().parents[4]/"mos_sdk/src/galaxea_r1pro/configs/mos2-real.json"


class CommandsTest(TestCase):
    def setUp(self):
        self.profile = RobotProfile.load(CFG)
        self.raw = dict(mode=3, names=arm_names("left")+arm_names("right"),
                        positions=LEFT+RIGHT, body_height=.43, stopped=False, motor_errors=[0]*27,
                        communication_timeouts=0, soft_stop_state=0, real_fk_valid=True,
                        collision_detected=False)
        self.started = Event()
        self.plans = []
        self.block = False
        self.final = dict(state="succeeded",target_reached=True,sequence=7,action_id="uuid")
        def reader(op, **kwargs):
            if op in ("snapshot","joints","status"):
                return self.raw
            if op == "lookup":
                return TCP[kwargs["source"].split("_")[0]]
            if op == "preview":
                return {"bytes":124}
            raise AssertionError(op)
        def run(req, cancel, update):
            self.plans.append(req["plan"])
            update("tracking", dict(sequence=7, action_id="uuid"))
            self.started.set()
            if self.block:
                if not cancel.wait(2.):
                    raise TimeoutError("No cancel")
                return dict(state="cancelled",held=True,sequence=7)
            return self.final
        client = self.enterContext(patch.object(mos_backend, "MosClient")).return_value
        client.request.side_effect = reader
        session = self.enterContext(patch.object(mos_commands, "ArmSession")).return_value
        session.run.side_effect = run
        self.sdk = self.enterContext(R1ProSDK.open(replace(self.profile,
                          options={**self.profile.options, "arm_planning": True})))
        self.service = R1ProAbilityService("joint_control", self.sdk)

    def wait(self, handle):
        end = time.monotonic()+1.
        while time.monotonic()<end:
            result = self.sdk.command.get(handle.command_id)
            if result.status not in (CommandStatus.RUNNING, CommandStatus.ACCEPTED):
                return result
            time.sleep(.005)
        self.fail("No terminal command")

    def test_locked(self):
        with R1ProSDK.open(self.profile) as sdk:
            with self.assertRaises(NotImplementedError):
                sdk.start_arm(JOINT,TASK)
            self.assertNotIn("joint_plan", sdk.state.capabilities().resources)
        self.assertFalse(self.plans)

    def test_right_single_joint(self):
        q = [.04]+RIGHT[1:]
        handle=self.sdk.joint.control_single_arm_joint(arm_side="right",positions=q[::-1],
                                                       joint_names=arm_names("right")[::-1])
        self.assertEqual(self.wait(handle).status,CommandStatus.SUCCEEDED)
        self.assertEqual(self.plans[0]["positions_rad"],LEFT+q)

    def test_atomic_joint(self):
        handle=self.sdk.joint.control_both_arms_joint(left_positions=LEFT,right_positions=RIGHT,
                 left_joint_names=arm_names("left"),right_joint_names=arm_names("right"))
        self.assertEqual(self.wait(handle).output["sequence"],7)
        self.assertEqual(len(self.plans),1)
        self.assertEqual(self.plans[0]["selected"],["left","right"])

    def test_both_orientations_required(self):
        with self.assertRaisesRegex(ValueError, "explicit orientations"):
            self.sdk.eef.control_both_arm(left_x=.61,left_y=.3,left_z=-.35,
                right_x=.61,right_y=-.3,right_z=-.35,left_frame_id="body_link",
                right_frame_id="body_link")
        self.assertFalse(self.plans)

    def test_atomic_eef(self):
        handle=self.sdk.eef.control_both_arm(left_x=.61,left_y=.3,left_z=-.35,
                     right_x=.61,right_y=-.3,right_z=-.35,left_frame_id="body_link",
                     right_frame_id="body_link",left_orientation_xyzw=[0.,0.,0.,1.],
                     right_orientation_xyzw=[0.,0.,0.,1.])
        self.assertEqual(self.wait(handle).status,CommandStatus.SUCCEEDED)
        self.assertEqual(len(self.plans),1)
        self.assertEqual(self.plans[0]["targets"]["right"]["position"][0],.61)

    def test_left_single_eef(self):
        handle=self.sdk.eef.control_single_arm(axis="left",frame_id="body_link",
                  x=.61,y=.3,z=-.35,orientation_xyzw=[0.,0.,0.,1.])
        self.assertEqual(self.wait(handle).status,CommandStatus.SUCCEEDED)
        self.assertEqual(self.plans[0]["targets"]["right"],TCP["right"])

    def test_ability_lifecycle(self):
        self.block=True
        record=self.service.invoke(JOINT,TASK)
        self.assertTrue(self.started.wait(1.))
        self.assertEqual(record["status"],"running")
        query=dict(invocation_id="test")
        self.assertEqual(self.service.invoke(JOINT,TASK)["command_id"],record["command_id"])
        self.assertEqual(self.service.invoke("GetExecution",query)["feedback"][0]["sequence"],7)
        with self.assertRaises(RuntimeError):
            self.sdk.start_arm(JOINT,TASK)
        result=self.service.invoke("StopExecution",query)
        self.assertEqual(result["status"],"stopped")
        self.assertEqual(self.service.invoke("GetExecution",query)["status"],"stopped")
        self.assertEqual(len(self.plans),1)
        self.assertFalse(self.sdk.safety.hold(("joint_control",),"test"))
        self.raw.update(stopped=True, soft_stop_state=2, sequence=7, stationary=True)
        self.assertTrue(self.sdk.safety.hold(("joint_control",),"test"))

    def test_failed_arrival_and_late_stop(self):
        self.final=dict(state="failed",message="Not reached")
        rec=self.service.invoke(JOINT,TASK)
        result=self.wait(Obj(**rec))
        self.assertEqual(result.status,CommandStatus.FAILED)
        self.assertEqual(self.service.invoke("StopExecution",dict(invocation_id="test"))["status"],"failed")

    def test_no_blind_retry(self):
        self.final=dict(state="succeeded",target_reached=False)
        h=self.sdk.start_arm(JOINT,TASK)
        self.assertEqual(self.wait(h).status,CommandStatus.UNKNOWN)
        with self.assertRaises(RuntimeError):
            self.sdk.start_arm(JOINT,TASK)

    def test_guards(self):
        for change in [dict(speed_rate=float("inf")),dict(speed_rate=True),dict(position_m=LEFT[:6]),
                       dict(position_m=[float('nan')]+LEFT[1:]),dict(effort=[1.]*7)]:
            with self.assertRaises(ValueError):
                self.sdk.start_arm(JOINT,dict(TASK,**change))
        for change in [dict(execute=False),dict(invocation_id="")]:
            with self.assertRaises(ValueError):
                self.service.invoke(JOINT,dict(TASK,**change))
        self.raw.update(stopped=True)
        with self.assertRaises(RuntimeError):
            self.sdk.start_arm(JOINT,TASK)
        self.assertFalse(self.plans)

    def test_cartesian_guards(self):
        for v in [dict(axis="wrong"),dict(frame_id="torso_link4"),
                  dict(target_pose=dict(POSE,target_x=float("nan"))),dict(target_pose=dict(POSE,w=0))]:
            with self.assertRaises(ValueError):
                self.sdk.start_arm("control_single_arm",dict(dict(axis="left",frame_id="body_link",
                                     target_pose=POSE),**v))
        self.assertFalse(self.plans)

    def test_speed_forwarded_once_without_clipping(self):
        for rate in (.01, .99, 1.):
            h = self.sdk.joint.control_single_arm_joint(
                arm_side="left", positions=LEFT, joint_names=arm_names("left"), speed_rate=rate)
            self.assertEqual(self.wait(h).status, CommandStatus.SUCCEEDED)
        self.assertEqual([p["speed_rate"] for p in self.plans], [.01, .99, 1.])

    def test_ability_passes_absolute_pose_and_rate_to_one_action(self):
        service = R1ProAbilityService("joint_eef_pose_control", self.sdk)
        target = dict(POSE, target_x=.95, z=.6, w=.8)
        data = dict(axis="left", frame_id="body_link", target_pose=target, speed_rate=.4)
        preview = self.sdk.preview("control_single_arm", data)
        record = service.invoke("control_single_arm", dict(data, execute=True, invocation_id="tcp"))
        self.assertEqual(self.wait(Obj(**record)).status, CommandStatus.SUCCEEDED)
        self.assertEqual(self.plans, [preview["plan"]])
        self.assertEqual(self.plans[0]["speed_rate"], .4)
        self.assertEqual(self.plans[0]["targets"]["left"],
                         dict(position=[.95,.3,-.35], orientation=[0.,0.,.6,.8]))
        self.assertEqual(self.plans[0]["targets"]["right"], TCP["right"])

    def test_out_of_contract_rate_preserves_mos_rejection(self):
        self.final = dict(state="failed", message="MOS rejected speed_rate")
        result = self.wait(self.sdk.start_arm(JOINT, dict(TASK, speed_rate=1.1)))
        self.assertEqual(self.plans[0]["speed_rate"], 1.1)
        self.assertEqual(result.status, CommandStatus.FAILED)
        self.assertEqual(result.error_message, self.final["message"])

    def test_joint_goal_is_forwarded_once_and_mos_rejection_propagates(self):
        q = [.3] + LEFT[1:]
        self.final = dict(state="failed", message="ROS goal rejected")
        result = self.wait(self.sdk.start_arm(JOINT, dict(TASK, position_m=q)))
        self.assertEqual(len(self.plans), 1)
        self.assertEqual(self.plans[0]["positions_rad"], q + RIGHT)
        self.assertEqual(result.status, CommandStatus.FAILED)
        self.assertEqual(result.error_message, self.final["message"])

    def test_cartesian_plan_does_not_infer_reachability_from_elbow(self):
        self.raw["positions"][3] = -.12
        h = self.sdk.start_arm("control_single_arm", dict(axis="left", frame_id="body_link",
                                                          target_pose=POSE))
        self.assertEqual(self.wait(h).status, CommandStatus.SUCCEEDED)
        self.assertEqual(self.plans[0]["targets"]["right"], TCP["right"])

    def test_close_cancels(self):
        self.block=True
        h=self.sdk.start_arm(JOINT,TASK)
        self.assertTrue(self.started.wait(1.))
        self.sdk.close()
        self.assertEqual(self.wait(h).status,CommandStatus.CANCELLED)

    def test_eef_service(self):
        s=R1ProAbilityService("joint_eef_pose_control",self.sdk)
        h=s.invoke("control_both_arm",dict(frame_id="body_link",left_target_pose=POSE,
                   right_target_pose=dict(POSE,target_y=-.3),invocation_id="both",execute=True))
        self.assertEqual(self.wait(Obj(**h)).status,CommandStatus.SUCCEEDED)
        self.assertEqual(s.invoke("GetExecution",dict(invocation_id="both"))["result"]["action_id"],"uuid")

    def test_ambiguous(self):
        for changes in (dict(preview=True),dict(check_only=True),dict(execute=False),
                        dict(expected_positions=[0.]*14)):
            with self.assertRaises(ValueError):
                self.sdk.start_arm(JOINT,dict(TASK,**changes))
        self.assertFalse(self.plans)


class WorkerTest(TestCase):
    """Simulate the ROS action boundary, including zero/stale and nonmatching feedback."""
    def test_mos_action_message_fields(self):
        from importlib import import_module
        def pose():
            return Obj(position=Obj(), orientation=Obj())
        def goal():
            return Obj(left_target=pose(), right_target=pose())
        modules = {
            "rclpy": Obj(), "rclpy.qos": Obj(qos_profile_sensor_data=None),
            "sensor_msgs.msg": Obj(JointState=Obj, Image=Obj),
            "mos_sdk_msgs.msg": Obj(RobotStatus=Obj),
            "mos_sdk_msgs.action": Obj(JointPlan=Obj(Goal=Obj), CartesianPlan=Obj(Goal=goal)),
        }
        with patch.dict(sys.modules, modules):
            reader = import_module(arm.__package__ + ".mos_reader")
            joint = reader.arm_goal(dict(kind="joint", positions_rad=LEFT+RIGHT, speed_rate=.01))
            self.assertEqual(joint.speed_rate, .01)
            self.assertEqual(joint.target_positions, LEFT+RIGHT)
            target = dict(position=[.95,.3,-.35], orientation=[0.,0.,.6,.8])
            msg = reader.arm_goal(dict(kind="cartesian", speed_rate=.42,
                                       targets=dict(left=target, right=TCP["right"])))
            self.assertEqual(msg.speed_rate, .42)
            self.assertEqual(vars(msg.left_target.position), dict(x=.95,y=.3,z=-.35))
            self.assertEqual(vars(msg.left_target.orientation), dict(x=0.,y=0.,z=.6,w=.8))
            self.assertEqual(msg.right_target.position.y, -.3)

    def simulate(self, case, cart=False):
        from galaxea_r1pro.galaxea_r1pro_0.transport.mos_joint_action import _NAMES
        t=[10.]
        q=LEFT+RIGHT
        target=[.04]+q[1:]
        tcp={k:dict(v) for k,v in TCP.items()}
        tcp["left"]=dict(tcp["left"],position=[.62,.3,-.35])
        plan=dict(kind="joint",selected=["left"],positions_rad=target,speed_rate=.03)
        if cart:
            plan=dict(kind="cartesian",selected=["left","right"],targets=tcp,
                      frame_id="body_link",speed_rate=.06)
        if case == "large_pose":
            plan["speed_rate"] = .35
            tcp["left"] = dict(position=[.90,.3,-.35], orientation=[0.,0.,.6,.8])
            tcp["right"] = dict(position=[.88,-.3,-.35], orientation=[0.,0.,-.6,.8])
        if case in ("wrist", "tcp_drift"):
            plan["selected"] = ["right"]
            tcp["left"] = TCP["left"]
            tcp["right"] = dict(TCP["right"], position=[.62,-.3,-.35])
            target = q.copy()
            target[5] += .1024  # sequence 12: left wrist moved with a fixed TCP
        req=dict(plan=plan, execute=True, height=.43, tcp=TCP, expected=q)
        arm.validate_arm_step(plan, q, TCP)
        p=Obj(sequence=5,error_code=0,plan_cmd_reject_code=0,feedback_age_s=.002,
              finished=True,reference_finished=True,feedback_valid=True,target_reached=True)
        s=Obj(control_mode=4 if cart else 3, body_height=.43,real_fk_valid=True,
              is_emergency_stopped=False,soft_stop_state=0,is_planning_completed=True,
              collision_status=Obj(detected=False),plan_status=p,
              motor_status=Obj(communication_consecutive_timeout_count=0,enable=[True]*27,error_code=[0]*27))
        flags=set()
        def poll():
            if 'sent' in flags:
                if case in ('cancel','unconfirmed'):
                    raise arm.UserCancel()
                if case=='disconnect':
                    raise ConnectionError()
        monitor=arm.ArmMonitor(None,req,Obj(poll=poll,received=True,report=lambda *a,**kw:None))
        def spin():
            t[0]+=.02
            active='sent' in flags
            if active and case=="stale":
                return
            if active:
                p.sequence=6
                p.target_reached=case!="miss"
                if case=="fault":
                    s.is_emergency_stopped=True
                if case=="controller_error":
                    p.error_code=2
            if 'cancel' in flags and case!="unconfirmed":
                s.soft_stop_state=2
            v=target.copy() if active else q.copy()
            if active and case=="drift":
                v[8]+=.018
            j=Obj(name=_NAMES,position=v,velocity=[0.]*14)
            desired = Obj(name=_NAMES, position=q, velocity=[0.]*14) if case=="wrist" else j
            monitor.msgs.update(s=s,a=j,d=desired)
            for side,point in (tcp if active else TCP).items():
                x,y,z=point["position"]
                if active and case=="tcp_drift" and side=="left":
                    x += .02
                rotation = Obj(**dict(zip("xyzw", point["orientation"])))
                monitor.msgs[side]=Obj(transform=Obj(translation=Obj(x=x,y=y,z=z),
                                                       rotation=rotation))
            for m in monitor.msgs.values():
                m.t=t[0]
        monitor.spin=spin
        def cancel():
            flags.add("cancel")
            return Obj(done=lambda:True)
        outcome=Obj(done=lambda:case in ("ok","miss","wrong_seq","wrist","drift","large_pose") or "cancel" in flags,
                    result=lambda:Obj(status=5 if "cancel" in flags else 4,
                                      result=Obj(success=True,status=Obj(sequence=8 if case=="wrong_seq" else 6))))
        handle=Obj(goal_id=Obj(uuid=[0]*16),accepted=case!="reject",
                   get_result_async=lambda:outcome,cancel_goal_async=cancel)
        def send(goal):
            self.assertNotIn("sent",flags)
            flags.add("sent")
            return Obj(done=lambda:True,result=lambda:handle)
        action=Obj(send_goal_async=send)
        env=dict(stamp=lambda m:m.t,time=Obj(monotonic=lambda:t[0],time=lambda:t[0]))
        modules={"action_msgs.msg":Obj(GoalStatus=Obj(STATUS_CANCELED=5,STATUS_SUCCEEDED=4))}
        with patch.dict(sys.modules,modules), patch.dict(vars(arm),env):
            result=monitor.execute(action,None,req)
        return result, flags

    def test_joint_success(self):
        result,_=self.simulate("ok")
        self.assertTrue(result["target_reached"])

    def test_cart_success(self):
        result,_=self.simulate("ok",cart=True)
        self.assertTrue(result["target_reached"])

    def test_active_tcp_travel_does_not_cancel_action(self):
        result, flags = self.simulate("large_pose", cart=True)
        self.assertEqual(result["state"], "succeeded")
        self.assertNotIn("cancel", flags)

    def test_redundant_wrist_is_not_a_tcp_failure(self):
        result, flags = self.simulate("wrist", cart=True)
        self.assertNotIn("cancel", flags)
        self.assertEqual(result["state"], "succeeded")
        self.assertAlmostEqual(result["actual"][5], .1024)
        self.assertEqual(result["errors"]["left"], [0., 0.])

    def test_real_tcp_drift_is_still_detected(self):
        result, flags = self.simulate("tcp_drift", cart=True)
        self.assertIn("cancel", flags)
        self.assertIn("TCP", result["message"])

    def test_joint_errors_are_diagnostic(self):
        result, flags = self.simulate("drift")
        self.assertNotIn("cancel", flags)
        self.assertEqual(result["state"], "succeeded")
        self.assertAlmostEqual(result["errors"]["right"][0], .018)

    def test_cancel_only_after_standstill(self):
        result,_=self.simulate("cancel")
        self.assertEqual(result["state"],"cancelled")
        self.assertTrue(result["held"])
        self.assertEqual(self.simulate("unconfirmed")[0]["state"],"unknown")

    def test_guard_cancellation(self):
        for case in ("fault","disconnect","controller_error","stale"):
            with self.subTest(case=case):
                result,flags=self.simulate(case)
                self.assertIn("cancel",flags)
                self.assertIn(result["state"], ("unknown","failed"))

    def test_no_false_success(self):
        for case in ("miss","wrong_seq","reject"):
            self.assertEqual(self.simulate(case)[0]["state"],"failed")

