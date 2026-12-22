"""Local-only entrypoint for MOS packages with isolated physical profiles."""
import sys,runpy,os,json,tempfile
from pathlib import Path
import werkzeug.serving
from flask import request,jsonify

# Constrain both the ability_py IPC server and the per-ability HTTP server.
make_server=werkzeug.serving.make_server
def local_server(host,*args,**kwargs):
    return make_server("127.0.0.1",*args,**kwargs)
werkzeug.serving.make_server=local_server
from ability_py.task_server import app

role=sys.argv.pop(1)
sys.path.insert(0,str(Path.home()/"workspace/semantic-v060/mos2"))
import mos_interlock as guard
from threading import Lock

bindings=[(n,i) for n in guard.BIND for (i,_,r) in guard.bindings(n) if r==role]
if bindings:
    # A private copy for this role only. The SDK's regular profile stays read-only.
    profile=json.loads(Path(os.environ["ROBOT_PROFILE_PATH"]).read_text())
    if profile["robot_id"]!="mos2-example" or profile["backend"]!="real":
        raise RuntimeError("wrong robot profile")
    if role in ("navigationg","chassis_move"):
        profile["options"]["navigation_control"]=True
    elif role=="gripper":
        profile["options"]["gripper_control"]=True
    elif role=="torso_control":
        profile["options"].update(torso_control=True,allow_mode_switch=True)
    elif role in ("joint_control","joint_eef_pose_control"):
        profile["options"].update(arm_planning=True,allow_mode_switch=True)
    elif role=="torso_control":
        profile["options"]["torso_control"]=True
    private=tempfile.TemporaryDirectory(prefix="mos2-af-")
    file=Path(private.name)/"profile.json"
    file.write_text(json.dumps(profile))
    os.environ["ROBOT_PROFILE_PATH"]=str(file)

used=set()
lock=Lock()

@app.before_request
def guarded_start():
    if request.path!="/api/task/start" or role in ("robot_observation","yolo_detect"):
        return
    data=request.get_json() or {}
    args=data.get("input") or {}
    idx=data.get("task_type")
    if type(idx)!=int or not isinstance(args,dict):
        return jsonify(error="invalid request"),403
    if role=="joint_eef_pose_control" and idx in (2,3,4):
        return jsonify(error="ForceAlign and CartesianServo are not enabled"),403
    first_control={"chassis_move":1,"navigationg":2,"joint_control":2,"joint_eef_pose_control":5,
                   "gripper":2,"torso_control":2}.get(role)
    if first_control is not None and idx in (first_control,first_control+1):
        if set(args)=={"invocation_id"} and args["invocation_id"]:
            return
        return jsonify(error="invalid query or stop"),403
    if args.get("preview") is True and "execute" not in args and "invocation_id" not in args:
        return
    match=next(((n,i) for n,i in bindings if i==idx),None)
    if not match:
        return jsonify(error="preview only"),403
    phase="authorize_before_safety"
    try:
        binding=guard.authorize(match[0],None,args,task_index=match[1])
        phase="safety_read"
        st=guard.safety(max_age_s=300.0)
        if st.get("state")=="UNAVAILABLE":
            raise PermissionError(st.get("read_error","safety unavailable"))
        phase="safety_check"
        if match in (("Navigationg.Demo",1),("JointControl.Demo",1),("JointEEFPoseControl.Demo",0),("JointEEFPoseControl.Demo",1),("Gripper.Demo",0),("Gripper.Demo",1),("TorsoControl.Demo",0)):
            if st.get("scene")!="insight_real_origin" or st.get("state") not in ("DISABLED","NORMAL","CLEAR","SAFE","IDLE"):
                raise PermissionError(f"scene={st.get('scene')} state={st.get('state')} not ready")
        elif not st["ready"]:
            raise PermissionError("safety stop unavailable")
        # Check for cancellation or supersession during safety polling.
        phase="authorize_after_safety"
        guard.authorize(match[0],None,args,task_index=match[1])
        phase="duplicate_invocation"
        inv=args["invocation_id"]
        with lock:
            if inv in used:
                raise PermissionError("already submitted")
            used.add(inv)
    except Exception as exc:
        return jsonify(guard.denial(match[0],idx,args,phase,exc)),403

runpy.run_path(str(Path(__file__).parent/"src/galaxea_r1pro_0/abilities"/role/"main.py"),run_name="__main__")

