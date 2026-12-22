"""Two Ability roles, real SDK, deterministic in-process ROS Action doubles."""
from concurrent.futures import Future
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest.mock import patch
import sys
import time

import pytest
import yaml

from galaxea_r1pro import R1ProSDK, RobotProfile
from galaxea_r1pro.galaxea_r1pro_0.backends import mos_backend, mos_commands
from galaxea_r1pro.galaxea_r1pro_0.transport import mos_nav_action as worker
from galaxea_r1pro.galaxea_r1pro_0.transport.mos_link import UserCancel
from galaxea_r1pro_0.service.ability_service import R1ProAbilityService
from galaxea_r1pro_0.tasks import role_task_types

CFG = Path(__file__).resolve().parents[4]/"mos_sdk/src/galaxea_r1pro/configs/mos2-real.json"
GOALS = [("chassis_move", "move_relative", dict(direction=4, distance=.1, angle=0.)),
         ("navigationg", "execute_target", dict(target_name="zero_point", motion_type=2))]


class FakeROS:
    received = True
    active = True
    accepted = True
    finish = True
    cancel_count = 0
    sent = 0
    server = True
    localized = True
    goal_id = Obj(uuid=list(range(16)))

    def __init__(self):
        self.result = Future()

    def poll(self):
        if self.stop.is_set():
            raise UserCancel("stop")

    def report(self, phase, **data):
        self.update(phase, data)

    def send_goal_async(self, goal, feedback_callback):
        self.sent += 1
        self.goal = vars(goal)
        feedback_callback(Obj(feedback=Obj(progress=.42, current_state="moving")))
        ack = Future()
        ack.set_result(self)
        if self.finish:
            self.resolve(4, 0)
        return ack

    def resolve(self, ros, status):
        self.result.set_result(Obj(status=ros, result=Obj(success=status == 0, status=status, message="end")))

    def get_result_async(self):
        return self.result

    def cancel_goal_async(self):
        self.cancel_count += 1
        self.resolve(5, 1 if self.action == "/move_relative" else 2)

    def run(self, req, stop, update):
        self.stop, self.update = stop, update
        def create(node, cls, action):
            self.action = action
            assert cls is (move if action == "/move_relative" else target)
            return self
        move, target = Obj(Goal=Obj), Obj(Goal=Obj)
        modules = {"mos_nav_interface.action": Obj(MoveRelative=move, StringGoal=target),
                   "rclpy.action": Obj(ActionClient=create),
                   "rclpy.serialization": Obj(serialize_message=lambda _: b"msg")}
        env = dict(Link=lambda:self, UserCancel=UserCancel,
                   rclpy=Obj(spin_once=lambda *a, **kw:time.sleep(.003)),
                   obs_localization=lambda *_:dict(available=self.localized, stamp=time.time(), reason="no pose"),
                   read=lambda *_:dict(stopped=False, soft_stop_state=0, collision_detected=False,
                                       communication_timeouts=0, motor_errors=[0]*27))
        with patch.dict(sys.modules, modules), patch.dict(vars(worker), env):
            return worker.run_navigation(None, dict(req, execute=not req.get("check_only")))

    def wait_for_server(self, timeout_sec):
        return self.server

    def destroy(self):
        pass


@pytest.fixture
def pair(monkeypatch):
    sim = FakeROS()
    profile = RobotProfile.load(CFG)
    monkeypatch.setattr(mos_backend,"MosClient",lambda _:Obj(connect=lambda:None, close=lambda:None, connected=True))
    monkeypatch.setattr(mos_commands.NavigationSession,"run",lambda _,*args:sim.run(*args))
    with R1ProSDK.open(replace(profile,options=dict(profile.options,navigation_control=True))) as sdk:
        yield sdk, sim


def wait(service, status=None):
    for _ in range(300):
        r = service.invoke("GetExecution", {"invocation_id":"id"})
        if (r["phase"] == status if status else r["status"] != "running"):
            return r
        time.sleep(.005)
    pytest.fail(str(r))


@pytest.mark.parametrize("role,task,goal",GOALS)
def test_roundtrip(pair,role,task,goal):
    sdk, sim = pair
    service = R1ProAbilityService(role, sdk)
    assert role_task_types(role) == (
        ((0, "move_relative"),) if role == "chassis_move" else ((0, "execute_target"), (1, "navigate_to_pose"))
    )
    folder = Path(__file__).resolve().parents[1]/"abilities"/role
    manifest = yaml.safe_load((folder/"ability.manifest.yaml").read_text())
    cr = yaml.safe_load(next((folder/"crs").glob("*.yaml")).read_text())["spec"]
    assert manifest["abilityName"] == cr["abilityName"]
    expected_tasks = (
        ("move_relative", "GetExecution", "StopExecution")
        if role == "chassis_move"
        else ("execute_target", "navigate_to_pose", "GetExecution", "StopExecution")
    )
    assert [(t["taskType"], t["taskName"]) for t in manifest["tasks"]] == list(enumerate(expected_tasks))
    assert cr["tasks"] == [dict(taskType=i, taskName=n) for i, n in enumerate(expected_tasks)]
    assert service.invoke(task,dict(goal,preview=True))["plan"]["goal"] == goal
    assert sdk.preflight_navigation(task,goal)["executed"] is False
    with pytest.raises(ValueError):
        service.invoke(task,dict(goal, execute=True))
    assert sim.sent == 0
    req = dict(goal, execute=True, invocation_id="id")
    rec = service.invoke(task, req)
    result = wait(service)
    assert result["status"] == "completed" and result["result"]["target_reached"]
    assert service.invoke(task,req)["command_id"] == rec["command_id"]
    assert sim.goal == goal and sim.sent == 1 and sim.action == "/"+task


@pytest.mark.parametrize("role,task,goal",GOALS)
@pytest.mark.parametrize("mode",["reject","timeout","cancel"])
def test_termination(pair,role,task,goal,mode):
    sdk, sim = pair
    sim.finish = False
    sim.accepted = mode != "reject"
    service = R1ProAbilityService(role, sdk)
    service.invoke(task,dict(goal,execute=True,invocation_id="id",timeout=.04 if mode=="timeout" else 4))
    if mode == "cancel":
        assert wait(service,"navigating")["progress"] == .42
        service.invoke("StopExecution", {"invocation_id":"id"})
    result = wait(service)
    assert result["status"] == ("stopped" if mode=="cancel" else "failed")
    assert sim.cancel_count == (mode!="reject")
    if mode=="timeout":
        assert result["result"]["cancel_reason"] == "timeout"


@pytest.mark.parametrize("field",["server","localized"])
def test_preflight(pair,field):
    sdk, sim = pair
    setattr(sim,field,False)
    with pytest.raises(RuntimeError):
        sdk.preflight_navigation("move_relative", {"angle":.5})
    assert sim.sent == 0


@pytest.mark.parametrize("task,params",[
    ("move_relative",dict(direction=9,distance=1)),("move_relative",dict(angle=3.15)),
    ("move_relative",dict(direction=0,distance=-1)),("move_relative",dict(distance=.5)),
    ("move_relative",dict(angle=float("nan"))),("move_relative",dict(target_x=.1)),
    ("execute_target",dict(target_name=" ")),("execute_target",dict(target_name="a",motion_type=True)),
    ("execute_target",dict(target_name="b",timeout=0)),("execute_target",dict(x=1,y=0)),
    ("navigate_to_pose",dict(x=1.0)),("navigate_to_pose",dict(x=1.0,y=2.0,yaw_deg=0,yaw_rad=0)),
    ("navigate_to_pose",dict(x=1.0,y=2.0,xy_tol=0)),("navigate_to_pose",dict(x=1.0,y=2.0,frame_id="base_link")),
    ("navigate_to_pose",dict(x=1.0,y=2.0,force_nav="yes"))])
def test_bad_goal(pair,task,params):
    with pytest.raises(ValueError):
        pair[0].preview(task,params)


def test_disabled_and_worker(pair):
    sdk, sim = pair
    with R1ProSDK.open(RobotProfile.load(CFG)) as disabled:
        with pytest.raises(NotImplementedError):
            disabled.chassis_move.move_relative(angle=.1,execute=True)
    assert sdk.preview("move_relative",dict(angle=.4))["plan"]["goal"]["distance"] == 0
    source = mos_commands.NavigationSession(sdk.profile.options)._source()
    compile(source,"jetson","exec")
    assert "def run_navigation(" in source and "def run_goal_pose(" in source and "def run_arm(" not in source
    assert sim.sent == 0


class FakeGoalPoseROS:
    received = True
    goal_subs = 1
    localized = True
    confidence = 95.0
    start_xy = (0.0, 0.0, 0.0)
    end_xy = (0.22, 1.34, 0.0)
    arrive_status = "goal reached"
    auto_arrive = True

    def __init__(self):
        self.published_goals = []
        self.cancel_msgs = []
        self.subs = {}
        self.current_xy = self.start_xy
        self.spin_count = 0

    def poll(self):
        if self.stop.is_set():
            raise UserCancel("stop")

    def report(self, phase, **data):
        self.update(phase, data)

    def create_subscription(self, _msg_type, topic, cb, _qos):
        self.subs[topic] = cb
        return topic

    def create_publisher(self, _msg_type, topic, _qos):
        ros = self

        class Pub:
            def get_subscription_count(self):
                return ros.goal_subs if topic == "/goal_pose" else 1

            def publish(self, msg):
                if topic == "/goal_pose":
                    ros.published_goals.append(msg)
                    if ros.auto_arrive:
                        ros.current_xy = ros.end_xy
                        if "/move_status" in ros.subs and ros.arrive_status is not None:
                            ros.subs["/move_status"](Obj(data=ros.arrive_status))
                elif topic == "/interrupt_sign":
                    ros.cancel_msgs.append(msg.data)

        return Pub()

    def destroy_subscription(self, _sub):
        pass

    def destroy_publisher(self, _pub):
        pass

    def get_clock(self):
        return Obj(now=lambda: Obj(to_msg=lambda: Obj(sec=0, nanosec=0)))

    def spin_once(self, _node, timeout_sec=0.04):
        self.spin_count += 1
        x, y, yaw = self.current_xy
        half = 0.5 * yaw
        if "/center_localization" in self.subs:
            self.subs["/center_localization"](Obj(pose=Obj(pose=Obj(
                position=Obj(x=x, y=y, z=0.0),
                orientation=Obj(x=0.0, y=0.0, z=__import__("math").sin(half), w=__import__("math").cos(half)),
            ))))
        if "/localization_confidence" in self.subs and self.confidence is not None:
            self.subs["/localization_confidence"](Obj(data=self.confidence))
        time.sleep(0.002)

    def run(self, req, stop, update):
        self.stop, self.update = stop, update
        self.current_xy = self.start_xy

        class PoseStamped:
            def __init__(self):
                self.header = Obj(frame_id="", stamp=None)
                self.pose = Obj(
                    position=Obj(x=0.0, y=0.0, z=0.0),
                    orientation=Obj(x=0.0, y=0.0, z=0.0, w=1.0),
                )

        class StringMsg:
            def __init__(self):
                self.data = ""

        modules = {
            "geometry_msgs.msg": Obj(PoseStamped=PoseStamped),
            "nav_msgs.msg": Obj(Odometry=object),
            "std_msgs.msg": Obj(Bool=object, Float32=object, String=StringMsg),
            "rclpy.qos": Obj(
                DurabilityPolicy=Obj(TRANSIENT_LOCAL=1),
                ReliabilityPolicy=Obj(RELIABLE=1),
                QoSProfile=lambda **kw: kw,
            ),
            "rclpy.serialization": Obj(serialize_message=lambda _: b"pose"),
        }
        env = dict(
            Link=lambda: self,
            UserCancel=UserCancel,
            rclpy=Obj(spin_once=self.spin_once),
            obs_localization=lambda *_: dict(available=self.localized, stamp=time.time(), reason="no pose"),
            read=lambda *_: dict(
                stopped=False, soft_stop_state=0, collision_detected=False,
                communication_timeouts=0, motor_errors=[0] * 27,
            ),
        )
        with patch.dict(sys.modules, modules), patch.dict(vars(worker), env):
            return worker.run_navigation(self, dict(req, execute=not req.get("check_only")))


@pytest.fixture
def goal_pose_pair(monkeypatch):
    sim = FakeGoalPoseROS()
    profile = RobotProfile.load(CFG)
    monkeypatch.setattr(mos_backend, "MosClient", lambda _: Obj(connect=lambda: None, close=lambda: None, connected=True))
    monkeypatch.setattr(mos_commands.NavigationSession, "run", lambda _, *args: sim.run(*args))
    with R1ProSDK.open(replace(profile, options=dict(profile.options, navigation_control=True))) as sdk:
        yield sdk, sim


def test_navigate_to_pose_roundtrip(goal_pose_pair):
    sdk, sim = goal_pose_pair
    service = R1ProAbilityService("navigationg", sdk)
    goal = dict(x=0.22, y=1.34, yaw_deg=0.0)
    prev = service.invoke("navigate_to_pose", dict(goal, preview=True))
    assert prev["preview"] is True and prev["executed"] is False
    assert prev["plan"]["action"] == "/goal_pose"
    assert prev["plan"]["goal"]["x"] == 0.22 and prev["plan"]["goal"]["y"] == 1.34

    chk = sdk.preflight_navigation("navigate_to_pose", goal)
    assert chk["executed"] is False and chk["within_tol"] is False
    assert len(sim.published_goals) == 0

    rec = service.invoke("navigate_to_pose", dict(goal, execute=True, invocation_id="id"))
    assert rec["task_name"] == "navigate_to_pose"
    res = wait(service)
    assert res["status"] == "completed" and res["result"]["target_reached"] is True
    assert len(sim.published_goals) == 1
    assert res["result"]["xy_err_m"] <= 0.03


def test_navigate_to_pose_skip_when_within_tol(goal_pose_pair):
    sdk, sim = goal_pose_pair
    sim.start_xy = (0.22, 1.34, 0.0)
    service = R1ProAbilityService("navigationg", sdk)
    service.invoke("navigate_to_pose", dict(x=0.22, y=1.34, yaw_deg=0.0, execute=True, invocation_id="id"))
    res = wait(service)
    assert res["status"] == "completed" and res["result"]["skipped"] is True
    assert len(sim.published_goals) == 0


def test_navigate_to_pose_cancel_and_timeout(goal_pose_pair):
    sdk, sim = goal_pose_pair
    sim.auto_arrive = False
    service = R1ProAbilityService("navigationg", sdk)
    service.invoke("navigate_to_pose", dict(x=0.22, y=1.34, execute=True, invocation_id="id", timeout=0.08))
    res = wait(service)
    assert res["status"] == "failed" and res["result"]["cancel_reason"] == "timeout"
    assert len(sim.cancel_msgs) == 3 and sim.cancel_msgs[0] == "[RESET] [CANCEL]"


def test_navigate_to_pose_tolerance_fail(goal_pose_pair):
    sdk, sim = goal_pose_pair
    sim.end_xy = (0.10, 1.34, 0.0)  # 12 cm error > 3 cm tol
    service = R1ProAbilityService("navigationg", sdk)
    service.invoke("navigate_to_pose", dict(x=0.22, y=1.34, execute=True, invocation_id="id"))
    res = wait(service)
    assert res["status"] == "failed" and res["result"]["target_reached"] is False
    assert "out of tolerance" in res["result"]["message"]

