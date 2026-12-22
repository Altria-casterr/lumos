"""End-to-end SDK and Ability tests using a ROS topic simulator. No live connections."""
from contextlib import nullcontext
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest import TestCase
from unittest.mock import patch
import sys
import time

from galaxea_r1pro import R1ProSDK, RobotProfile
from galaxea_r1pro.galaxea_r1pro_0.backends import mos_backend, mos_commands
from galaxea_r1pro.galaxea_r1pro_0.transport import mos_gripper_action as worker
from galaxea_r1pro_0.service.ability_service import R1ProAbilityService

SINGLE, BOTH = "HandleSingleGripper", "HandleBothGripper"
CFG = Path(__file__).resolve().parents[4]/"mos_sdk/src/galaxea_r1pro/configs/mos2-real.json"


class Simulator:
    def __init__(self):
        self.published = {}
        self.now = 10.
        self.total = 0
        self.case = "ok"
        self.created = []

    def create_publisher(self, kind, topic, depth):
        self.created.append(topic)
        side = topic.split("/")[-1].split("_")[0]
        def publish(msg):
            if self.case == "partial" and side == "right":
                raise RuntimeError("Second publish failed")
            self.total += 1
            self.published[side] = msg.data
        return Obj(publish=publish, get_subscription_count=lambda:1)

    def get_subscriptions_info_by_topic(self, topic):
        if self.case == "missing":
            return []
        return [Obj(node_name="mos_sdk_interface",topic_type="std_msgs/msg/Float64")]

    def count_publishers(self, topic):
        return int(topic in self.created)

    def destroy_publisher(self, pub):
        pass

    def read(self, *args):
        q = [0., 0.]
        if self.published:
            q = [-1.5*self.published.get("left",0.), 1.5*self.published.get("right",0.)]
            if self.case == "blocked":
                q[1] = .3
        return dict(names=["left_gripper_joint", "right_gripper_joint"], positions=q,
                    stamp=10. if self.case=="stale" else self.now, status_stamp=self.now,
                    motor_errors=[0]*27, stationary=True, stopped=self.case=="stop",
                    soft_stop_state=0, collision_detected=False, communication_timeouts=0)

    def sleep(self, secs):
        self.now += secs

    def run(self, req, cancel, update):
        def poll():
            if self.published and self.case=="cancel":
                raise worker.UserCancel()
        link = Obj(received=True,poll=poll,report=lambda event,**data:update(event,data))
        clock = Obj(time=lambda:self.now,monotonic=lambda:self.now,sleep=self.sleep)
        env = dict(Link=lambda:link, time=clock, read=self.read,
                   rclpy=Obj(spin_once=lambda node,timeout_sec:self.sleep(timeout_sec)),
                   preview_message=lambda p:{s:12 for s in p["selected"]},
                   open=lambda *args:nullcontext(Obj(fileno=lambda:0)),
                   fcntl=Obj(flock=lambda *args:None,LOCK_EX=1,LOCK_NB=2))
        modules = {"std_msgs.msg":Obj(Float64=Obj)}
        with patch.dict(sys.modules, modules), patch.dict(vars(worker), env):
            return worker.run_gripper(self,dict(req,execute=not req.get("check_only")))


class GripperTest(TestCase):
    def setUp(self):
        self.sim = Simulator()
        self.profile = RobotProfile.load(CFG)
        client = self.enterContext(patch.object(mos_backend,"MosClient")).return_value
        client.request.side_effect = self.sim.read
        session = self.enterContext(patch.object(mos_commands,"GripperSession")).return_value
        session.run.side_effect = self.sim.run
        opts = dict(self.profile.options,gripper_control=True)
        self.sdk = self.enterContext(R1ProSDK.open(replace(self.profile,options=opts)))
        self.service = R1ProAbilityService("gripper_controller", self.sdk)

    def wait(self, query):
        end = time.monotonic()+2
        while time.monotonic()<end:
            result = query()
            if result["status"] not in ("running","accepted"):
                return result
            time.sleep(.005)
        self.fail("No terminal result")

    def finish(self, handle):
        def query():
            r = self.sdk.command.get(handle.command_id)
            return dict(status=r.status.value,result=r.output)
        return self.wait(query)

    def both(self):
        req = dict(execute=True,invocation_id="pair",left_position=25,right_position=50,
                   timeout=.45,tol=2.)
        rec = self.service.invoke(BOTH,req)
        result = self.wait(lambda:self.service.invoke("GetExecution",dict(invocation_id="pair")))
        self.assertEqual(rec["command_id"],self.service.invoke(BOTH,req)["command_id"])
        return result

    def test_both_and_duplicate(self):
        r = self.both()
        self.assertEqual(r["status"],"completed")
        self.assertEqual(self.sim.total,2)
        self.assertEqual(self.sim.published,dict(left=.75,right=.5))
        self.assertTrue(r["result"]["target_reached"])
        for side, value in (("left",25),("right",50)):
            self.assertEqual(r["result"]["grippers"][side]["opening_percent"],value)
            self.assertTrue(r["result"]["grippers"][side]["reached"])

    def test_single_left_open(self):
        self.service.invoke(SINGLE,dict(hand="left",position=100,execute=True,invocation_id="open"))
        r=self.wait(lambda:self.service.invoke("GetExecution",dict(invocation_id="open")))
        self.assertEqual(r["status"],"completed")
        self.assertEqual(self.sim.published,{"left":0.})
        self.assertGreaterEqual(r["result"]["elapsed"],.1)

    def test_single_right_close(self):
        h=self.sdk.gripper.control_single_gripper(arm_side="right",position=0)
        r=self.finish(h)
        self.assertEqual(self.sim.published,{"right":1.})
        self.assertEqual(r["status"],"succeeded")
        self.assertEqual(r["result"]["grippers"]["right"]["position_rad"],1.5)

    def test_both_sdk(self):
        h=self.sdk.gripper.control_both_gripper(left_position=0,right_position=100)
        self.assertEqual(self.finish(h)["status"],"succeeded")
        self.assertEqual(self.sim.published,{"left":1.,"right":0.})

    def test_blocked_requires_both(self):
        self.sim.case="blocked"
        r=self.both()
        self.assertEqual(r["status"],"failed")
        self.assertFalse(r["result"]["target_reached"])
        self.assertTrue(r["result"]["grippers"]["left"]["reached"])
        self.assertFalse(r["result"]["grippers"]["right"]["reached"])
        self.assertEqual(self.sim.total,2)

    def test_missing_subscriber(self):
        self.sim.case="missing"
        self.assertEqual(self.both()["status"],"failed")
        self.assertFalse(self.sim.published)

    def test_estop(self):
        self.sim.case="stop"
        self.assertEqual(self.both()["status"],"failed")
        self.assertFalse(self.sim.published)

    def test_partial_publish(self):
        self.sim.case="partial"
        r=self.both()
        self.assertEqual(r["status"],"interrupted")
        self.assertEqual(r["result"]["published"],["left"])
        with self.assertRaises(RuntimeError):
            self.sdk.gripper.control_single_gripper(arm_side="right", position=50.)

    def test_no_false_cancel(self):
        self.sim.case="cancel"
        self.assertEqual(self.both()["status"],"interrupted")

    def test_stale_never_confirms(self):
        self.sim.case="stale"
        self.assertEqual(self.both()["status"],"interrupted")

    def test_disabled_and_read_only(self):
        with R1ProSDK.open(self.profile) as sdk:
            with self.assertRaises(NotImplementedError):
                sdk.gripper.control_single_gripper(arm_side="left",position=25)
            check=sdk.preflight_gripper(SINGLE,dict(hand="left",position=25))
            self.assertFalse(check["executed"])
            self.assertFalse(self.sim.created)

    def test_invalid(self):
        for change in [dict(hand="both"),dict(position=101),dict(position=-1),dict(speed=.5),
                       dict(effort=.3),dict(speed_rate=.5),dict(position=True),dict(tol=-1),
                       dict(timeout=0),dict(execute=False),dict(invocation_id="")]:
            data=dict(hand="left",position=20,execute=True,invocation_id="invalid")
            data.update(change)
            with self.assertRaises(ValueError):
                self.service.invoke(SINGLE,data)
        self.assertFalse(self.sim.created)

    def test_tolerance_and_settling_use_new_samples(self):
        tracker = worker.OpeningTracker(dict(
            plan=dict(kind="gripper", selected=["left"], close_ratio={"left":.5}),
            calibration={"left":[0.,-1.5]}, tol=2., timeout=2., loop_period=.1))
        raw = self.sim.read()
        for stamp, value in [(10.,50.), (10.01,50.), (10.04,50.), (10.06,53.),
                             (10.12,51.), (10.12,51.), (10.17,51.)]:
            raw.update(stamp=stamp, positions=[-1.5*(1-value/100),0.])
            self.assertFalse(tracker.observe(raw, sent=10.))
        raw.update(stamp=10.23)
        self.assertTrue(tracker.observe(raw, sent=10.))

    def test_arm_option_does_not_enable_grippers(self):
        opts = dict(self.profile.options, arm_planning=True)
        with R1ProSDK.open(replace(self.profile, options=opts)) as sdk:
            svc=R1ProAbilityService("gripper_controller",sdk)
            with self.assertRaises(NotImplementedError):
                svc.invoke(SINGLE, dict(hand="right",position=0,execute=True,invocation_id="no"))
        self.assertFalse(self.sim.created)
