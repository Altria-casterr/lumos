"""P20 lift tests. No connection to ROS."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest.mock import Mock
import time
import pytest
from galaxea_r1pro import R1ProSDK, RobotProfile
from galaxea_r1pro.galaxea_r1pro_0.backends import mos_backend, mos_commands
from galaxea_r1pro.galaxea_r1pro_0.transport import mos_torso_action as lift
from galaxea_r1pro_0.service.ability_service import R1ProAbilityService
from galaxea_r1pro_0.tasks import role_task_types

CFG = Path(__file__).resolve().parents[4]/"mos_sdk/src/galaxea_r1pro/configs/mos2-real.json"
ABS, REL = "set_body_height", "move_body_height"


def snapshot(height=.45, hanging=False):
    names = [part[0] for chain in lift.LIFT_MODEL["chains"] for part in chain]
    q = [0.]*7 if hanging else [.7,0.,0.,-1.9,0.,0.,0.]
    return dict(names=names+["body_joint"],positions=q+q+[height],body_height=height,age_s=.01,
                real_fk_valid=True,stationary=True,stopped=False,soft_stop_state=0,
                collision_detected=False,communication_timeouts=0,motor_errors=[0]*27)


@pytest.mark.parametrize("task,data",[(ABS,dict(height=.5)),(ABS,dict(height=-.31)),
    (ABS,dict(height=True)),(REL,dict(delta_height=float("inf"))),(REL,dict(height=.1)),
    (ABS,dict(height=.4,speed_rate=0)),(ABS,dict(height=.4,speed_rate=1.01)),
    (ABS,dict(height=.4,timeout=0)),(ABS,dict(height=.4,tol=-1)),
    (REL,dict(delta_height=.01,height=.44))])
def test_invalid(task,data):
    with pytest.raises(ValueError):
        lift.lift_request(task,data)


def test_clearance():
    plan = lift.lift_request(REL,dict(delta_height=-.04))["plan"]
    with pytest.raises(ValueError):
        lift.lift_plan(plan,snapshot(hanging=True))
    with pytest.raises(ValueError):
        lift.lift_plan(plan,snapshot(-.28))
    with pytest.raises(RuntimeError):
        lift.lift_ready(dict(snapshot(),age_s=1))


@pytest.mark.parametrize("task,data,goal",[(ABS,dict(height=.48),.48),(REL,dict(delta_height=-.01),.44),
                                         (REL,dict(delta_height=.02),.47),
    (ABS,dict(height=.4522, tol=.02, skip_if_stable=True),.4522)])
def test_service(monkeypatch,task,data,goal):
    assert role_task_types("torso_control")==((0,ABS),(1,REL))
    profile=RobotProfile.load(CFG)
    client=Mock(connected=True)
    client.request.return_value=snapshot()
    monkeypatch.setattr(mos_backend,"MosClient",lambda _:client)
    with R1ProSDK.open(profile) as sdk:
        with pytest.raises(NotImplementedError):
            sdk.torso.move_body_height(.02,execute=True)
    calls=[]
    def session(self,req,cancel,update):
        info=lift.lift_plan(req["plan"],snapshot())
        calls.append(info)
        if data.get("skip_if_stable"):
            assert req["skip_if_stable"] is True
            return dict(info,state="succeeded",target_reached=True,executed=False,skipped=True)
        return dict(info,state="succeeded",target_reached=True,executed=True)
    monkeypatch.setattr(mos_commands.TorsoSession,"run",session)
    with R1ProSDK.open(replace(profile,options=dict(profile.options,torso_control=True))) as sdk:
        s=R1ProAbilityService("torso_control",sdk)
        assert s.invoke(task,dict(data,preview=True))["plan"]["target_height"]==pytest.approx(goal)
        with pytest.raises(ValueError):
            s.invoke(task,dict(data,execute=True))
        req=dict(data,execute=True,invocation_id="id")
        rec=s.invoke(task,req)
        assert s.invoke(task,req)["command_id"]==rec["command_id"]
        for _ in range(100):
            result=s.invoke("GetExecution",dict(invocation_id="id"))
            if result["status"]!="running":
                break
            time.sleep(.005)
        assert result["status"]=="completed" and len(calls)==1
        assert calls[0]["target_height"]==pytest.approx(goal)
        if data.get("skip_if_stable"):
            assert result["result"]["skipped"] and result["result"]["executed"] is False


@pytest.mark.parametrize("mode",["arrive","cancel","timeout","missing","conflict"])
def test_feedback(monkeypatch,mode):
    clock=[0.]
    holds=[]
    def read(*args):
        clock[0]+=.05
        return dict(snapshot(.48 if mode=="arrive" else .46),joint_stamp_ns=int(clock[0]*1e9),
                    age_s=1 if mode=="missing" else .01)
    def poll():
        if mode=="cancel":
            raise lift.UserCancel("stop")
    monkeypatch.setattr(lift,"time",Obj(monotonic=lambda:clock[0]))
    monkeypatch.setattr(lift,"read",read,raising=False)
    req=lift.lift_request(ABS,dict(height=.48,timeout=.8))
    info=lift.lift_plan(req["plan"],snapshot())
    result=lift.watch_lift(None,req,info,Obj(poll=poll,report=Mock()),holds.append,lambda:mode!="conflict")
    assert result["state"]==dict(arrive="succeeded",cancel="cancelled",timeout="failed",
                                missing="unknown",conflict="unknown")[mode]
    assert holds==([.46] if mode in ("cancel","timeout") else [])


def test_target_echo_cannot_signal_arrival(monkeypatch):
    clock=[0.]
    def read(_, req):
        assert req["op"]=="snapshot"
        clock[0]+=.05
        h=.35+min(clock[0],2.)*.05
        return dict(snapshot(h),body_height=.45,joint_stamp_ns=int(clock[0]*1e9))
    monkeypatch.setattr(lift,"time",Obj(monotonic=lambda:clock[0]))
    monkeypatch.setattr(lift,"read",read,raising=False)
    req=lift.lift_request(REL,dict(delta_height=.1))
    info=lift.lift_plan(req["plan"],dict(snapshot(.35),body_height=.3506))
    assert info["target_height"]==pytest.approx(.45)
    result=lift.watch_lift(None,req,info,Mock(),Mock(),lambda:True)
    assert result["state"]=="succeeded" and result["elapsed"]>=2.
    assert result["actual_height"]==pytest.approx(.45)


@pytest.mark.parametrize("mode", ["stable", "outside", "default", "drift", "stale",
                                  "foreign", "duplicate", "incoming", "late_conflict", "oscillating",
                                  "resolved", "unresolved", "replacement", "resolved_foreign",
                                  "early_message", "unknown_and_foreign", "late_unknown"])
def test_start_prepare_guard(monkeypatch, mode):
    import sys
    from unittest.mock import mock_open
    clock = Obj(t=100.)
    def advance(*args, **kw):
        clock.t += .05
    monkeypatch.setattr(lift, "time", Obj(monotonic=lambda:clock.t, time=lambda:clock.t))
    monkeypatch.setattr(lift, "open", mock_open(), raising=False)
    monkeypatch.setitem(sys.modules, "fcntl", Obj(flock=Mock(), LOCK_EX=1, LOCK_NB=2))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", Obj(Float64MultiArray=Obj))
    monkeypatch.setitem(sys.modules, "rclpy.serialization", Obj(serialize_message=lambda x:b"x"))
    monkeypatch.setattr(lift, "rclpy", Obj(spin_once=advance), raising=False)
    monkeypatch.setattr(lift, "qos_profile_sensor_data", 1, raising=False)
    monkeypatch.setattr(lift, "Link", lambda:Mock(received=True))
    monkeypatch.setattr(lift, "obs_read", lambda *_:dict(valid=True, vx_m_s=0, vy_m_s=0, yaw_rate_rad_s=0), raising=False)
    count = 0
    def read(*args):
        nonlocal count
        count += 1
        advance()
        height = .45210083
        if mode == "outside" or (mode == "drift" and count > 1):
            height = .1522
        if mode == "oscillating":
            height += .002*(count % 2)
        stamp = clock.t - (1 if mode=="stale" else 0)
        return dict(snapshot(height), status_stamp=clock.t, joint_stamp_ns=int(stamp*1e9))
    monkeypatch.setattr(lift, "read", read, raising=False)
    monkeypatch.setattr(lift, "watch_lift", lambda *_:dict(executed=True))
    node = Mock()
    node.get_name.return_value = "af_mos_observer"
    node.get_subscriptions_info_by_topic.return_value = [
        Obj(node_name="mos_sdk_interface", topic_type="std_msgs/msg/Float64MultiArray")]
    pub = node.create_publisher.return_value
    pub.get_subscription_count.return_value = 2
    def publishers(topic):
        names = ["mos_power_interface", node.get_name()]
        if mode == "foreign" or (mode == "late_conflict" and count >= 3):
            names.append("other_lift")
        if mode == "duplicate":
            names.append(node.get_name())
        if mode in ("resolved", "unresolved", "replacement", "resolved_foreign",
                    "early_message", "unknown_and_foreign"):
            if clock.t < 100.6 or mode == "unresolved":
                names[0] = "_NODE_NAME_UNKNOWN_"
            elif mode == "resolved_foreign":
                names[0] = "other_lift"
        if mode == "unknown_and_foreign":
            names.append("other_lift")
        if mode == "late_unknown" and count:
            names[0] = "_NODE_NAME_UNKNOWN_"
        if mode in ("incoming", "early_message"):
            node.create_subscription.call_args.args[2](Obj(data=[.2,.3]))
        return [Obj(node_name=name, node_namespace="/", endpoint_gid=[9 if mode == "replacement" and clock.t >= 100.6 and idx == 0 else idx])
                for idx, name in enumerate(names)]
    node.get_publishers_info_by_topic.side_effect = publishers
    data = dict(height=.4522, tol=.02, execute=True)
    if mode not in ("default", "resolved"):
        data["skip_if_stable"] = True
    req = dict(lift.lift_request(ABS,data),execute=True)
    if mode in ("default","outside","resolved"):
        assert lift.run_torso(node,req)["executed"]
        pub.publish.assert_called_once()
        if mode == "resolved":
            assert 100.6 <= clock.t < 101
        return
    if mode == "stable":
        result = lift.run_torso(node,req)
        assert result["skipped"] and not result["executed"] and result["target_reached"]
        assert result["stable_samples"] >= 3 and result["stable_span_s"] >= .18
    else:
        expected = dict(foreign="other_lift@02", late_conflict="other_lift@02",
                        duplicate="duplicate_node", incoming="unexpected_message.*source=unknown",
                        drift="left tolerance", stale="Stale", oscillating="stability not confirmed")
        expected.update(unresolved="unresolved_node.*pending_gids=00", replacement="pending_gids=00",
                        resolved_foreign="foreign_node.*other_lift@00", early_message="unexpected_message",
                        unknown_and_foreign="other_lift@02", late_unknown="_NODE_NAME_UNKNOWN_")
        error = TimeoutError if mode in ("unresolved", "replacement") else RuntimeError
        with pytest.raises(error, match=expected[mode]):
            lift.run_torso(node,req)
        if mode in ("early_message","unknown_and_foreign"):
            assert clock.t == 100.
        if error is TimeoutError:
            assert 103.35 <= clock.t < 103.5
    pub.publish.assert_not_called()
