"""Offline right TCP action and cancellation protocol."""
import sys,unittest
from types import SimpleNamespace as S
from unittest.mock import patch
from galaxea_r1pro.galaxea_r1pro_0.transport import mos_right_action as m,mos_joint_action as j

def point(x,y,z):
    return dict(position=[x,y,z],orientation=[0.,0.,0.,1.])
def tr(side,p,t):
    x,y,z=p['position']
    return S(header=S(frame_id='real_robot/body_link'),t=t,child_frame_id='real_robot/mos_sdk/'+side+'_tcp',
             transform=S(translation=S(x=x,y=y,z=z),rotation=S(x=0.,y=0.,z=0.,w=1.)))
def pose():
    return S(position=S(),orientation=S())
hold=point(.75,.28,-.20)
prev=point(.34,-.25,-.92)
target=point(.38,-.25,-.90)
q=[0.]*10+[-.52,0.,0.,0.]
plan=dict(kind='cartesian',frame_id='body_link',selected=['right'],speed_rate=.08,
          targets=dict(left=hold,right=target))
req=dict(expected=q,plan=plan,start_tcp=prev,hold=hold)
class TestRightPlan(unittest.TestCase):
    def test_bounds(self):
        for change in [dict(frame_id='base_link'),dict(selected=['left']),dict(speed_rate=.8),
                       dict(targets=dict(right=point(.75,-.25,-.2))),dict(targets=dict(right=point(float('nan'),-.25,-.2)))]:
            with self.assertRaises(ValueError):m.right_limits(dict(req,plan=dict(plan,**change)))
    def test_elbow(self):
        with self.assertRaises(ValueError):m.right_limits(dict(req,expected=[0.]*14))
    def test_prep(self):
        a=[0.]*10+[-.3,0.,0.,0.]
        p=dict(kind='joint',selected=['right'],speed_rate=.03,positions_rad=q)
        with patch.object(m,'difference',j.difference,create=True):
            m.right_limits(dict(plan=p,expected=a))
            with self.assertRaises(ValueError):
                m.right_limits(dict(plan=dict(p,positions_rad=[.05]+q[1:]),expected=a))
    def test_plan(self):
        self.simulate("ok")
    def test_estop(self):
        self.simulate("stop")
    def test_other_arm(self):
        self.simulate("left")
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
        s=S(control_mode=4,real_fk_valid=True,is_emergency_stopped=False,soft_stop_state=0,
            collision_status=S(detected=False),motor_status=motor,is_planning_completed=True,plan_status=p,body_height=.4301)
        callbacks={}
        def spin(node,timeout_sec):
            t[0]+=.02
            actual=q[:]
            if "sent" in flags:
                p.sequence=5
                if case=="left":actual[0]=.04
                if case=="stop":s.is_emergency_stopped=True
                if case=="stale":return
                if case=="ok":
                    p.target_reached=True
                    actual=q[:]
            for key,cb in callbacks.items():
                if key=='/tf':
                    right=target if 'sent' in flags else prev
                    cb(S(transforms=[tr('left',hold,t[0]),tr('right',right,t[0])]))
                    continue
                msg=s if key=="s" else S(name=j._NAMES,position=actual,velocity=[0.]*14)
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
            self.assertEqual(g.right_target.position.x,target['position'][0])
            self.assertEqual(g.left_target.position.y,hold['position'][1])
            flags.add("sent")
            return S(done=lambda:True,result=lambda:handle)
        ac=S(wait_for_server=lambda **kw:True,send_goal_async=send,destroy=lambda:None)
        node=S(create_subscription=subscribe,destroy_subscription=lambda sub:None)
        modules={"rclpy.action":S(ActionClient=lambda *a:ac),"tf2_msgs.msg":S(TFMessage=S),"mos_sdk_msgs.action":S(JointPlan=S(Goal=S),CartesianPlan=S(Goal=lambda:S(left_target=pose(),right_target=pose()))),
                 "action_msgs.msg":S(GoalStatus=S(STATUS_CANCELED=5,STATUS_SUCCEEDED=4))}
        env=dict(joint_vector=j.joint_vector,check_health=j.check_health,difference=j.difference,rclpy=S(spin_once=spin),qos_profile_sensor_data=1,STATUS='s',JOINTS='a',JointState=S,
                 RobotStatus=S,stamp=lambda msg:msg.t,time=S(time=lambda:t[0],monotonic=lambda:t[0]),
                 select=S(select=lambda *a:([1] if case=="link" and "sent" in flags else [],[],[])))
        with patch.dict(sys.modules,modules),patch.dict(vars(m),env):
            if case=="ok":
                self.assertTrue(m.run_right_step(node,req)["target_reached"])
            else:
                with self.assertRaises(RuntimeError):m.run_right_step(node,req)
                self.assertEqual("cancel" in flags,case!="never")




class TestBodyMirror(unittest.TestCase):
    def test_body_pose(self):
        from galaxea_r1pro.galaxea_r1pro_0.backends.mos_targets import mirror_body_pose
        original = dict(position=dict(x=.75,y=.28,z=-.2),
                        orientation=dict(x=-.5,y=-.5,z=-.5,w=.5))
        self.assertEqual(mirror_body_pose(original),
                         dict(target_x=.75,target_y=-.28,target_z=-.2,x=.5,y=-.5,z=.5,w=.5))
        self.assertEqual(original['position']['y'],.28)

    def test_bad_quaternion(self):
        from galaxea_r1pro.galaxea_r1pro_0.backends.mos_targets import mirror_body_pose
        with self.assertRaises(ValueError):
            mirror_body_pose(dict(position=dict(x=.75,y=.28,z=-.2),
                                  orientation=dict(x=0,y=0,z=0,w=0)))
