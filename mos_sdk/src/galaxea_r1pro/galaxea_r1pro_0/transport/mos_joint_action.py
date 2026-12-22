"""Container-side low-speed left joint plan. Loaded only for an explicitly armed session."""
import fcntl
import math
import select
import sys
import time

_SUFFIXES = ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow_pitch',
             'wrist_yaw','wrist_roll','wrist_pitch')
_NAMES = [f'{side}_{s}_joint' for side in ('left','right') for s in _SUFFIXES]
_RIGHT_TOL = 0.010
_LEFT_TOL = 0.012


def difference(a,b):
    if len(a)!=len(b) or not a or not all(math.isfinite(v) for v in [*a,*b]):
        raise ValueError('Incomplete joint feedback')
    return max(abs(x-y) for x,y in zip(a,b))


def joint_vector(msg, field='position'):
    values = getattr(msg,field)
    if len(msg.name)!=len(values) or len(set(msg.name))!=len(msg.name):
        raise ValueError('Bad joint sample')
    by_name=dict(zip(msg.name,values))
    out=[by_name[key] for key in _NAMES]
    if not all(map(math.isfinite,out)):
        raise ValueError('Non-finite joint value')
    return out


def check_health(s, mode=3):
    m=s.motor_status
    if (s.control_mode!=mode or not s.real_fk_valid or s.is_emergency_stopped or s.soft_stop_state
            or s.collision_status.detected or m.communication_consecutive_timeout_count
            or len(m.error_code)<14 or any(m.error_code) or len(m.enable)<14 or not all(m.enable[:14])):
        raise RuntimeError('Controller health, mode or motor check failed')


def check_step(req):
    start=req['expected']
    target=req['left']
    speed=req['speed']
    if len(start)!=14 or len(target)!=7 or not 0.02<=speed<=0.05:
        raise ValueError('Expected 14 starting angles, seven left angles and 0.02-0.05 speed')
    if difference(target,start[:7])>0.27 or difference(target[4:],start[4:7])>0.001:
        raise ValueError('Step too large or wrist targets changed')
    if difference(start,start)!=0:
        raise ValueError('Invalid starting pose')
    if not all(lo<=v<=hi for lo,v,hi in zip((-.27,-.05,-.20,-1.70),target,(.04,.12,.04,.01))):
        raise ValueError('Outside forward-lift envelope')


def check_window(s,actual,desired,start,goal):
    check_health(s)
    err=difference(actual[7:],start[7:])
    if err>_RIGHT_TOL or difference(desired[7:],start[7:])>0.002:
        raise RuntimeError('Right arm deviation')
    if difference(actual[:7],desired[:7])>0.06:
        raise RuntimeError('Left arm tracking error')
    for initial,final,v in zip(start[:7],goal[:7],actual[:7]):
        if not min(initial,final)-0.025<=v<=max(initial,final)+0.025:
            raise RuntimeError('Left arm left the requested joint interval')
    return err


def run_left_step(node,req):
    from rclpy.action import ActionClient
    from mos_sdk_msgs.action import JointPlan
    from action_msgs.msg import GoalStatus
    check_step(req)
    with open('/tmp/af_left_joint_action.lock','a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        action=ActionClient(node,JointPlan,'/sdk/arm/joint_plan_action')
        msgs={}
        subs=[]
        goal_handle=None
        outcome=None
        def sample(key):
            def receive(msg):
                msgs[key]=msg
            return receive
        def spin():
            rclpy.spin_once(node,timeout_sec=.01)
        def fresh():
            return len(msgs)==3 and all(-.03<=time.time()-stamp(v)<.18 for v in msgs.values())
        def lost_link():
            return bool(select.select([sys.stdin],[],[],0)[0])
        try:
            for key,topic,kind in [('s',STATUS,RobotStatus),('actual',JOINTS,JointState),
                                   ('desired','/desired_robot/joint_states',JointState)]:
                subs.append(node.create_subscription(kind,topic,sample(key),qos_profile_sensor_data))
            if not action.wait_for_server(timeout_sec=1.5):
                raise RuntimeError('Missing JointPlan action')
            until=time.monotonic()+2
            ready_since=None
            start=req['expected']
            target=req['left']+start[7:]
            max_right=0.
            while True:
                spin()
                if time.monotonic()>until:
                    raise RuntimeError('Not ready: missing fresh stationary state')
                if not fresh():
                    ready_since=None
                    continue
                s=msgs['s']
                actual=joint_vector(msgs['actual'])
                desired=joint_vector(msgs['desired'])
                check_window(s,actual,desired,start,target)
                if not s.is_planning_completed or not s.plan_status.finished:
                    raise RuntimeError('Another plan is active')
                if difference(desired,start)>.002 or difference(actual,start)>.013:
                    raise RuntimeError('Start pose changed; no goal sent')
                if max(map(abs,joint_vector(msgs['actual'],'velocity')))>.035:
                    ready_since=None
                    continue
                ready_since=ready_since or time.monotonic()
                if time.monotonic()-ready_since>.25:
                    break
            if lost_link():
                raise RuntimeError('Connection closed before dispatch')
            initial_seq=s.plan_status.sequence
            goal=JointPlan.Goal()
            goal.target_positions=list(map(float,target))
            goal.speed_rate=float(req['speed'])
            t0=time.monotonic()
            future=action.send_goal_async(goal)
            while not future.done():
                spin()
                if time.monotonic()-t0>1.5:
                    raise RuntimeError('Acceptance unknown, do not repeat')
            goal_handle=future.result()
            if not goal_handle.accepted:
                raise RuntimeError('JointPlan rejected')
            outcome=goal_handle.get_result_async()
            stable=None
            peak=0.
            samples=0
            last_stamp=None
            while time.monotonic()-t0<8:
                spin()
                if lost_link() or not fresh():
                    raise RuntimeError('SSH input lost or stale feedback')
                s=msgs['s']
                plan=s.plan_status
                actual=joint_vector(msgs['actual'])
                desired=joint_vector(msgs['desired'])
                max_right=max(max_right,check_window(s,actual,desired,start,target))
                velocity=max(map(abs,joint_vector(msgs['actual'],'velocity')[:7]))
                peak=max(peak,velocity)
                if velocity>.55:
                    raise RuntimeError('Unexpected left arm velocity')
                if plan.sequence not in (initial_seq,initial_seq+1) or plan.error_code or plan.plan_cmd_reject_code:
                    raise RuntimeError('Unexpected plan sequence or controller fault')
                if stamp(msgs['actual'])!=last_stamp:
                    samples+=1
                    last_stamp=stamp(msgs['actual'])
                if not outcome.done():
                    continue
                response=outcome.result()
                if response.status!=GoalStatus.STATUS_SUCCEEDED or not response.result.success:
                    raise RuntimeError('Action failed: '+response.result.message)
                if plan.sequence!=initial_seq+1 or not s.is_planning_completed:
                    continue
                reached=(plan.finished and plan.feedback_valid and plan.target_reached
                         and 0<=plan.feedback_age_s<.15 and difference(actual[:7],target[:7])<=_LEFT_TOL
                         and difference(desired,target)<=.002 and velocity<.035)
                stable=(stable or time.monotonic()) if reached else None
                if stable and time.monotonic()-stable>.25:
                    return dict(sequence=plan.sequence,elapsed=time.monotonic()-t0,
                                action_id=bytes(goal_handle.goal_id.uuid).hex(),
                                target=target,actual=actual,max_right_rad=max_right,
                                left_error_rad=difference(actual[:7],target[:7]),peak_rad_s=peak,
                                samples=samples,target_reached=True,stamp=last_stamp)
            raise RuntimeError(f'Arrival unconfirmed: seq={plan.sequence}, feedback={plan.feedback_valid}, reached={plan.target_reached}, actual={actual}')
        except BaseException as exc:
            if goal_handle is not None and goal_handle.accepted and (outcome is None or not outcome.done()):
                cancel=goal_handle.cancel_goal_async()
                end=time.monotonic()+1.3
                while time.monotonic()<end and (not cancel.done() or not outcome or not outcome.done()):
                    spin()
                confirmed=bool(outcome and outcome.done() and outcome.result().status==GoalStatus.STATUS_CANCELED)
                raise RuntimeError(f'{exc}; ROS cancellation confirmed={confirmed}') from exc
            raise
        finally:
            for sub in subs:
                node.destroy_subscription(sub)
            action.destroy()
