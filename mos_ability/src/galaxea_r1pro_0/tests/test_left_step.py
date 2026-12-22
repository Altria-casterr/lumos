"""In-process simulation of the ROS protocol. No network or hardware."""
import sys,unittest
from types import SimpleNamespace as S
from unittest.mock import patch
from galaxea_r1pro.galaxea_r1pro_0.transport import mos_joint_action as m

q=[0.,0.,-.16,-.07,-.23,-.02,-.05]+[.01,0.,-.05,-.1,.2,.13,-.07]
goal=[-.01,.005,-.15,-.15]+q[4:7]
req={'left':goal,'expected':q,'speed':.03}

class TestPlan(unittest.TestCase):
    def test_bounds(self):
        for change in [dict(left=[0.]*6),dict(left=[0.,0.,0.,-1.]+goal[4:]),
                       dict(speed=.6),dict(left=[float("nan")]+goal[1:]),dict(left=goal[:4]+[0.]*3)]:
            with self.assertRaises(ValueError):m.check_step(dict(req,**change))
    def test_plan(self):
        self.simulate("ok")
    def test_estop(self):
        self.simulate("stop")
    def test_other_arm(self):
        self.simulate("right")
    def test_no_arrival(self):
        self.simulate("never")
    def test_stale(self):
        self.simulate("stale")
    def test_disconnect(self):
        self.simulate("link")
    def simulate(self,case):
        t=[10.]
        flags=set()
        motor=S(communication_consecutive_timeout_count=0,error_code=[0]*27,enable=[True]*27)
        p=S(finished=True,sequence=4,error_code=0,plan_cmd_reject_code=0,feedback_age_s=.01,
            feedback_valid=True,target_reached=False)
        s=S(control_mode=3,real_fk_valid=True,is_emergency_stopped=False,soft_stop_state=0,
            collision_status=S(detected=False),motor_status=motor,is_planning_completed=True,plan_status=p)
        callbacks={}
        def spin(node,timeout_sec):
            t[0]+=.02
            actual=q[:]
            if "sent" in flags:
                p.sequence=5
                if case=="right":actual[8]=.02
                if case=="stop":s.is_emergency_stopped=True
                if case=="stale":return
                if case=="ok":
                    p.target_reached=True
                    actual=goal+q[7:]
            for key,cb in callbacks.items():
                msg=s if key=="s" else S(name=m._NAMES,position=actual,velocity=[0.]*14)
                msg.t=t[0]
                cb(msg)
        def subscribe(typ,key,cb,qos):
            callbacks[key]=cb
        def cancel():
            flags.add("cancel")
            return S(done=lambda:True)
        outcome=S(done=lambda:case in ("ok","never") or "cancel" in flags,
                  result=lambda:S(status=5 if "cancel" in flags else 4,result=S(success=True)))
        handle=S(accepted=True,get_result_async=lambda:outcome,cancel_goal_async=cancel,goal_id=S(uuid=[1]*16))
        def send(g):
            self.assertNotIn("sent",flags)
            self.assertEqual(g.target_positions,goal+q[7:])
            flags.add("sent")
            return S(done=lambda:True,result=lambda:handle)
        ac=S(wait_for_server=lambda **kw:True,send_goal_async=send,destroy=lambda:None)
        node=S(create_subscription=subscribe,destroy_subscription=lambda sub:None)
        modules={"rclpy.action":S(ActionClient=lambda *a:ac),"mos_sdk_msgs.action":S(JointPlan=S(Goal=S)),
                 "action_msgs.msg":S(GoalStatus=S(STATUS_CANCELED=5,STATUS_SUCCEEDED=4))}
        env=dict(rclpy=S(spin_once=spin),qos_profile_sensor_data=1,STATUS='s',JOINTS='a',JointState=S,
                 RobotStatus=S,stamp=lambda msg:msg.t,time=S(time=lambda:t[0],monotonic=lambda:t[0]),
                 select=S(select=lambda *a:([1] if case=="link" and "sent" in flags else [],[],[])))
        with patch.dict(sys.modules,modules),patch.dict(vars(m),env):
            if case=="ok":
                self.assertTrue(m.run_left_step(node,req)["target_reached"])
            else:
                with self.assertRaises(RuntimeError):m.run_left_step(node,req)
                self.assertEqual("cancel" in flags,case!="never")
