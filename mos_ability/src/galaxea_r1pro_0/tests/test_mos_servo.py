"""No physical controller. Exercise real SDK routing and Jetson interpolator."""
from dataclasses import replace
import math
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest.mock import Mock
import time
import pytest
from galaxea_r1pro import R1ProSDK,RobotProfile
from galaxea_r1pro.galaxea_r1pro_0.backends import mos_backend,mos_commands
from galaxea_r1pro.galaxea_r1pro_0.transport import mos_servo as servo
from galaxea_r1pro_0.service.ability_service import R1ProAbilityService

CFG=Path(__file__).resolve().parents[4]/"mos_sdk/src/galaxea_r1pro/configs/mos2-real.json"
ONE,BOTH=servo.SERVO_TASKS


def pose(x=0.,angle=0.):
    return dict(position=[x,0.,0.],orientation=[0.,0.,math.sin(angle/2),math.cos(angle/2)])


def request(side):
    points=[pose(.01,.1),pose(.025,-.1),pose()]
    if side=="both":
        return BOTH,dict(waypoints=[{"left_"+k:v for k,v in p.items()} |
            {"right_"+k:v for k,v in pose(-p["position"][0]*2).items()} for p in points])
    return ONE,dict(axis=side,waypoints=points)


@pytest.fixture
def sdk(monkeypatch):
    p=RobotProfile.load(CFG)
    monkeypatch.setattr(mos_backend,"MosClient",lambda _:Mock(connected=True))
    monkeypatch.setattr(mos_backend.MosBackend,"arm_feedback",lambda _:dict(
        stationary=True,stopped=False,soft_stop_state=0,collision_detected=False,mode_id=3,
        tcp=dict(left=pose(),right=pose()),torso=dict(body_joint_m=.45),joints=dict(positions_rad=[0.]*14)))
    with R1ProSDK.open(replace(p,options=dict(p.options,cartesian_servo=True,allow_mode_switch=True))) as s:
        yield s


@pytest.mark.parametrize("side",["left","right","both"])
def test_route(sdk,side,monkeypatch):
    task,data=request(side)
    service=R1ProAbilityService("joint_eef_pose_control",sdk)
    preview=service.invoke(task,dict(data,preview=True))
    assert preview["executed"] is False and len(preview["segment_ticks"])==3
    calls=[]
    def run(self,req,cancel,update):
        calls.append(req)
        if req.get("check_only"):
            return dict(state="checked",executed=False)
        update("servo",dict(progress=.5))
        return dict(state="succeeded",target_reached=True,executed=True)
    monkeypatch.setattr(mos_commands.ServoSession,"run",run)
    assert not sdk.preflight_arm(task,data)["executed"]
    with pytest.raises(ValueError):
        service.invoke(task,dict(data,execute=True))
    req=dict(data,execute=True,invocation_id="xyz")
    rec=service.invoke(task,req)
    assert service.invoke(task,req)["command_id"]==rec["command_id"]
    for _ in range(100):
        rec=service.invoke("GetExecution",dict(invocation_id="xyz"))
        if rec["status"]!="running":
            break
        time.sleep(.005)
    assert rec["status"]=="completed" and len(calls)==2
    plan=calls[-1]["plan"]
    spans,total=servo.servo_segments(plan,calls[-1]["tcp"])
    frames=list(servo.servo_frames(spans))
    assert len(frames)==total+1
    for (_,a),(_,b) in zip(frames,frames[1:]):
        for s in servo.ARMS:
            dp,dr=servo.pose_error(a[s],b[s])
            assert dp*100<=.05001 and dr*100<=.30001
            if side not in (s,"both"):
                assert b[s]==pose()
    offset=0
    for j,(_,goal,n) in enumerate(spans,1):
        offset+=n
        assert frames[offset]==(j,goal)


@pytest.mark.parametrize("bad",[dict(axis="both"),dict(waypoints=[]),dict(waypoints=[{}]),
    dict(linear_speed=0),dict(angular_speed=float("nan")),dict(frame_id="map"),dict(speed_rate=.1),
    dict(timeout=.001),dict(waypoints=[dict(position=[1,2,3],orientation=[0,0,0,0])])])
def test_invalid(sdk,bad):
    with pytest.raises(ValueError):
        sdk.preview(ONE,dict(request("left")[1],**bad))


def test_shortest_arc():
    a=pose()
    b=servo.aligned(a,pose(angle=2*math.pi-.1))
    assert servo.pose_error(a,servo.interpolate_tcp(a,b,.5))[1]==pytest.approx(.05)


def test_disabled(sdk):
    with R1ProSDK.open(RobotProfile.load(CFG)) as robot:
        with pytest.raises((NotImplementedError,ValueError)):
            robot.eef.control_single_arm_trajectory(**request("left")[1],execute=True)
    source=mos_commands.ServoSession(sdk.profile.options)._source()
    compile(source,"jetson","exec")
    assert "del run_arm" in source


@pytest.mark.parametrize("case",["finish","cancel","tracking","lag","timeout"])
def test_stream(monkeypatch,case):
    clock=[1.]
    def spin(node,timeout_sec):
        clock[0]+=max(timeout_sec,.000001) if case!="lag" else .08
    monkeypatch.setattr(servo,"rclpy",Obj(spin_once=spin),raising=False)
    monkeypatch.setattr(servo,"time",Obj(monotonic=lambda:clock[0]))
    start=dict(left=pose(),right=pose())
    spans,total=servo.servo_segments(dict(waypoints=[dict(left=pose(.04))],
        linear_speed=.05,angular_speed=.3),start)
    link=Mock()
    sent=[start]
    def poll():
        if case=="cancel" and len(sent)>4:
            raise servo.UserCancel()
    link.poll.side_effect=poll
    mon=servo.ServoMonitor(None,dict(plan=dict(kind="cartesian_servo"),expected=[],tcp=start,height=.4),link)
    mon.feedback=lambda _:(start if case=="tracking" else sent[-1],0.)
    def run():
        return mon.stream(spans,total,.1 if case=="timeout" else 4.,sent.append,lambda:None)
    if case=="finish":
        assert run()["pairs_sent"]>total+20
    else:
        with pytest.raises({"tracking":RuntimeError,"cancel":servo.UserCancel}.get(case,TimeoutError)):
            run()
        assert len(sent)<=total


@pytest.mark.parametrize("case",["check","success","cancel","fault","restore_error"])
def test_mode_lifecycle(sdk,monkeypatch,tmp_path,case):
    import sys
    from contextlib import nullcontext
    task,data=request("both")
    req=servo.servo_request(sdk._backend,task,data)
    req.update(check_only=case=="check",execute=case!="check")
    time_s=[0.]
    sent=[]
    modes=[3]
    actual=dict(req["tcp"])
    def spin(*args,**kwargs):
        time_s[0]+=max(.00001,kwargs.get("timeout_sec",.01))
    def poll():
        if case=="cancel" and len(sent)>6:
            raise servo.UserCancel("stop")
    def feedback(self,mode):
        if case=="fault" and len(sent)>10:
            raise RuntimeError("Lost feedback")
        return dict(actual),0.
    def switch(self):
        if case=="restore_error" and self.mode==3:
            raise TimeoutError("Restore failed")
        modes.append(self.mode)
    def publish(topic):
        side="left" if "left" in topic else "right"
        def send(msg):
            actual[side]=msg
            sent.append(side)
        return Obj(publish=send,get_subscription_count=lambda:1)
    node=Mock()
    node.create_publisher.side_effect=lambda cls,topic,d:publish(topic)
    node.count_publishers.return_value=0
    node.get_subscriptions_info_by_topic.return_value=[Obj(node_name="mos_sdk_interface",
        topic_type="geometry_msgs/msg/PoseStamped")]
    for key,val in {"time":Obj(monotonic=lambda:time_s[0]),"rclpy":Obj(spin_once=spin),
                    "Link":lambda:Obj(poll=poll,report=Mock()),"servo_message":lambda p,t:p,
                    "open":lambda *_: (tmp_path/"lock").open("a"),
                    "obs_read":lambda *_:dict(valid=True,vx_m_s=0.,vy_m_s=0.,yaw_rate_rad_s=0.)}.items():
        monkeypatch.setattr(servo,key,val,raising=False)
    for key,val in {"switch":switch,"subscribe":lambda self:None,"ready":lambda self:(3,1),
                    "wait_mode":feedback,"feedback":feedback,"fresh":lambda self:True,
                    "spin":lambda self:spin(),"__init__":servo.ServoMonitor.__init__}.items():
        monkeypatch.setattr(servo.ServoMonitor,key,val)
    def subscribe(self):
        self.msgs["s"]=Obj(control_mode=2)
    monkeypatch.setattr(servo.ServoMonitor,"subscribe",subscribe)
    for name,value in {"geometry_msgs.msg":Obj(PoseStamped=Obj),
                       "mos_sdk_msgs.srv":Obj(SetControlMode=Obj),
                       "rclpy.serialization":Obj(serialize_message=lambda m:b"test")}.items():
        monkeypatch.setitem(sys.modules,name,value)
    if case in ("fault","restore_error"):
        with pytest.raises((RuntimeError,TimeoutError)):
            servo.run_servo(node,req)
        return
    result=servo.run_servo(node,req)
    if case=="check":
        assert modes==[3] and not sent and not node.create_publisher.called and not result["executed"]
    else:
        assert modes==[3,2,3] and sent and sent==["left","right"]*(len(sent)//2)
        assert result["state"]==("cancelled" if case=="cancel" else "succeeded")
        if case=="cancel":
            assert result["held"] and len(sent)<12

