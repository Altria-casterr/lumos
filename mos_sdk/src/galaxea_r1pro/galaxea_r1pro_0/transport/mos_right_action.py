"""Guarded right-arm plans. The SSH reader injects ROS types and joint helpers."""
import math
import time
import sys
import select
import fcntl


def pose_error(a,b):
    for v in (a,b):
        if (len(v['position'])!=3 or len(v['orientation'])!=4 or
                not all(map(math.isfinite,v['position']+v['orientation'])) or
                abs(math.hypot(*v['orientation'])-1)>.0001):
            raise ValueError('Malformed TCP pose')
    dot=sum(x*y for x,y in zip(a['orientation'],b['orientation']))
    return math.dist(a['position'],b['position']),2*math.acos(min(1.,abs(dot)))


def measured(tr):
    v=tr.transform.translation
    q=tr.transform.rotation
    return dict(position=[v.x,v.y,v.z],orientation=[q.x,q.y,q.z,q.w])


def right_limits(req):
    plan=req['plan']
    cart=plan['kind']=='cartesian'
    a=req['expected']
    if len(a)!=14 or not all(map(math.isfinite,a)) or plan['selected']!=['right']:
        raise ValueError('Expected right-only plan and 14 starting angles')
    if not .02<=plan['speed_rate']<=(.08 if cart else .035):
        raise ValueError('Outside speed bounds')
    if cart:
        if plan['frame_id']!='body_link' or a[10]>-.49:
            raise ValueError('Wrong frame or elbow too straight')
        right=plan['targets']['right']
        dp,dr=pose_error(req['start_tcp'],right)
        x,y,z=right['position']
        if dp>.125 or dr>.23 or not (.30<x<.80 and -.36<y<-.20 and -.97<z<-.14):
            raise ValueError('TCP target outside step envelope')
    else:
        b=plan['positions_rad']
        if (plan['kind']!='joint' or len(b)!=14 or not -.53<=b[10]<a[10]<=-.09 or
                difference(a,b)>.23 or difference(a[:10]+a[11:],b[:10]+b[11:])>.0005):
            raise ValueError('Only small right elbow preflex permitted')


def switch_cartesian(node):
    from mos_sdk_msgs.srv import SetControlMode
    client=node.create_client(SetControlMode,'/sdk/set_control_mode')
    try:
        if not client.wait_for_service(timeout_sec=1.):
            raise RuntimeError('Mode service unavailable')
        future=client.call_async(SetControlMode.Request(mode=4))
        rclpy.spin_until_future_complete(node,future,timeout_sec=1.5)
        if not future.done() or not future.result().success:
            raise RuntimeError('Mode switch unconfirmed')
    finally:
        node.destroy_client(client)


def run_right_step(node,req):
    from rclpy.action import ActionClient
    from mos_sdk_msgs.action import JointPlan,CartesianPlan
    from action_msgs.msg import GoalStatus
    from tf2_msgs.msg import TFMessage
    right_limits(req)
    plan=req['plan']
    cart=plan['kind']=='cartesian'
    start=req['expected']
    mode=4 if cart else 3
    allow_trim=cart and req.get('allow_trim') is True
    fixed=req.get('left_reference')
    if allow_trim and (not fixed or difference(start[:7],fixed)>.22):
        raise ValueError('Missing or changed left joint baseline')
    switch=cart and req.get('switch') is True
    previous=req.get('previous_joint_sequence') if cart else None
    kind=CartesianPlan if cart else JointPlan
    goal=kind.Goal()
    if cart:
        for side in ('left','right'):
            dst=getattr(goal,side+'_target')
            val=plan['targets'][side]
            dst.position.x,dst.position.y,dst.position.z=map(float,val['position'])
            r=dst.orientation
            r.x,r.y,r.z,r.w=map(float,val['orientation'])
    else:
        goal.target_positions=list(map(float,plan['positions_rad']))
    goal.speed_rate=float(plan['speed_rate'])
    with open('/tmp/af_left_joint_action.lock','a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        action=ActionClient(node,kind,'/sdk/arm/'+plan['kind']+'_plan_action')
        subs=[]
        msgs={}
        goal_handle=outcome=None
        max_left=peak=0.
        def spin():
            rclpy.spin_once(node,timeout_sec=.01)
        def transforms(msg):
            for tr in msg.transforms:
                if tr.header.frame_id=='real_robot/body_link':
                    for side in ('left','right'):
                        if tr.child_frame_id=='real_robot/mos_sdk/'+side+'_tcp':
                            msgs[side]=tr
        def fresh():
            return len(msgs)==5 and all(-.03<=time.time()-stamp(v)<.18 for v in msgs.values())
        def lost_link():
            return bool(select.select([sys.stdin],[],[],0)[0])
        def check(wanted):
            nonlocal max_left,peak
            s=msgs['s']
            check_health(s,wanted)
            a=joint_vector(msgs['a'])
            d=joint_vector(msgs['d'])
            v=max(map(abs,joint_vector(msgs['a'],'velocity')))
            peak=max(peak,v)
            left=measured(msgs['left'])
            right=measured(msgs['right'])
            dl,rl=pose_error(left,req['hold'])
            max_left=max(max_left,dl)
            if (dl>.006 or rl>.025 or difference(a[:7],start[:7])>(.088 if allow_trim else .022)
                    or (allow_trim and (difference(a[:7],fixed)>.28 or max(map(abs,joint_vector(msgs['a'],'velocity')[:7]))>.12)) or
                    difference(a,d)>.055 or v>.55 or not abs(s.body_height-.4301)<.003):
                raise RuntimeError(f'Tracking, height or hold fault: left={dl,rl} speed={v} joints={a}')
            st=s.plan_status
            switched=(wanted==4 and previous is not None and st.sequence==previous
                      and st.finished and st.reference_finished and st.error_code==4)
            resumed=(wanted==4 and req.get('cancelled_sequence')==st.sequence
                     and st.finished and not st.reference_finished and st.error_code==3
                     and not s.is_emergency_stopped and not s.soft_stop_state)
            if (st.error_code and not (switched or resumed)) or st.plan_cmd_reject_code:
                raise RuntimeError(str(s.plan_status))
            if cart:
                dp,dr=pose_error(right,req['start_tcp'])
                if dp>.14 or dr>.26 or difference(a[7:],start[7:])>.27 or a[10]>-.47:
                    raise RuntimeError('Right arm outside Cartesian step')
            elif (difference(a[:10]+a[11:],start[:10]+start[11:])>.014
                  or not plan['positions_rad'][10]-.018<=a[10]<=start[10]+.018):
                raise RuntimeError('Unexpected motion during preflex')
            return s,a,d,v,right
        def ready(wanted):
            until=time.monotonic()+2.
            stable=None
            while time.monotonic()<until:
                spin()
                if not fresh():
                    stable=None
                    continue
                s,a,d,v,right=check(wanted)
                dp,dr=pose_error(right,req['start_tcp'])
                if (not s.is_planning_completed or not s.plan_status.finished or
                        difference(a,start)>.008 or difference(d,start)>.012 or dp>.005 or dr>.016):
                    raise RuntimeError(f'Start changed or planner busy: {s.plan_status}, err={dp,dr}')
                if lost_link():
                    raise RuntimeError('Link closed')
                stable=(stable or time.monotonic()) if v<.035 else None
                if stable and time.monotonic()-stable>.25:
                    return s.plan_status.sequence
            raise RuntimeError('Fresh stationary state unavailable')
        try:
            for key,topic,typ in [('s',STATUS,RobotStatus),('a',JOINTS,JointState),
                                  ('d','/desired_robot/joint_states',JointState)]:
                subs.append(node.create_subscription(typ,topic,lambda msg,k=key:msgs.update({k:msg}),qos_profile_sensor_data))
            subs.append(node.create_subscription(TFMessage,'/tf',transforms,qos_profile_sensor_data))
            if not action.wait_for_server(timeout_sec=1.5):
                raise RuntimeError('Missing ROS action')
            if cart:
                dl,rl=pose_error(plan['targets']['left'],req['hold'])
                if dl>.003 or rl>.012:
                    raise RuntimeError('Left TCP changed')
            if switch:
                before_switch=ready(3)
                if previous is not None and previous!=before_switch:
                    raise RuntimeError('Previous plan sequence changed')
                previous=before_switch
                switch_cartesian(node)
                msgs.clear()
            seq=ready(mode)
            if req.get('cancelled_sequence') not in (None,seq):
                raise RuntimeError('Changed plan after cancellation')
            if previous is not None and previous!=seq:
                raise RuntimeError('Another plan since preflex')
            t0=time.monotonic()
            future=action.send_goal_async(goal)
            while not future.done():
                spin()
                if time.monotonic()-t0>1.5:
                    raise RuntimeError('Acceptance unknown, do not repeat')
            goal_handle=future.result()
            if not goal_handle.accepted:
                raise RuntimeError('Goal rejected')
            outcome=goal_handle.get_result_async()
            stable=None
            while time.monotonic()-t0<9:
                spin()
                if lost_link() or not fresh():
                    raise RuntimeError('SSH input lost or stale feedback')
                s,a,d,v,right=check(mode)
                st=s.plan_status
                if st.sequence not in (seq,seq+1):
                    raise RuntimeError('Another plan detected')
                if not outcome.done():
                    continue
                response=outcome.result()
                if response.status!=GoalStatus.STATUS_SUCCEEDED or not response.result.success:
                    raise RuntimeError('Action failed: '+response.result.message)
                if cart:
                    dp,dr=pose_error(right,plan['targets']['right'])
                    arrived=dp<=.004 and dr<=.015
                else:
                    arrived=difference(a,plan['positions_rad'])<.01
                reached=(st.sequence==seq+1 and s.is_planning_completed and st.finished and
                         st.feedback_valid and st.target_reached and 0<=st.feedback_age_s<.15 and
                         v<.035 and arrived)
                stable=(stable or time.monotonic()) if reached else None
                if stable and time.monotonic()-stable>.25:
                    return dict(sequence=st.sequence,elapsed=time.monotonic()-t0,
                                action_id=bytes(goal_handle.goal_id.uuid).hex(),
                                actual=a,right=right,left=measured(msgs['left']),
                                max_left_m=max_left,peak_rad_s=peak,mode=mode,
                                target_reached=True,stamp=stamp(msgs['a']))
            raise RuntimeError(f'Arrival unconfirmed: {st}, right={right}, joints={a}')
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


