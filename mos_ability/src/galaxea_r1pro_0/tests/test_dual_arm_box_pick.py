from types import SimpleNamespace
import numpy as np
import pytest
from scipy.spatial.transform import Rotation as Rot

from galaxea_r1pro_0.abilities.dual_arm_box_pick.geometry import (
    geometry, select, project, SIDES, check_rims, lower_box_zone)
from galaxea_r1pro_0.abilities.dual_arm_box_pick.kinematics import (
    P20, fk, orientation, DEFAULT_START_JOINTS)
from galaxea_r1pro_0.service.ability_service import R1ProAbilityService


def base(z=-1.3748):
    t = np.eye(4)
    t[:3, 3] = [-.158, 0, z]
    return dict(source_frame="base_link", target_frame="body_link", matrix=t.tolist())


def box(x=.76, y=.025, z=-.46, index=1, cls="gray_box"):
    return dict(class_name=cls, center_robot=[x,y,z], index=index,
                bounds_robot={"min":[.55,-.24,-.60], "max":[.96,.29,-.36]})


def test_select_body_xy():
    rows = select([box(.25, cls="gray_box_p"), box(.7,.5,0,2), box(.76,0,-1,3)])
    assert [r["index"] for r in rows] == [3,2]
    assert not select([])
    with pytest.raises(ValueError):
        select([box(np.nan)])


def test_height_and_offsets():
    g = geometry(box(), 955, base(), -.063)
    np.testing.assert_allclose(g["center"], [.76,.025,-.4828])
    for s, sign in zip(SIDES, [1,-1]):
        p = g["points"][s]
        np.testing.assert_allclose(p["rim"], [.76,.025+sign*.265,-.3628])
        np.testing.assert_allclose(p["pre"], [.76,.025+sign*.365,-.1628])
        np.testing.assert_allclose(p["lower"], [.76,.025+sign*.365,-.2028])
        np.testing.assert_allclose(p["grasp"], [.76,.025+sign*.305,-.2028])
        np.testing.assert_allclose(p["lift"], [.76,.025+sign*.305,-.1028])
    other = geometry(box(z=-.9), 955, base(-1.1748), -.063)
    assert other["center"][2] == pytest.approx(-.2828)
    assert "depth_center_height_disagreement" in other["warnings"]


def test_depth_is_diagnostic_only():
    g = geometry(box(), 955, base(), -.063)
    p = np.array(g["points"]["left"]["rim"])
    check_rims(g, np.tile(p + [0,0,.022], (50,1)))
    assert "left_rim_depth_disagreement" in g["warnings"]
    assert "right_rim_insufficient_depth" in g["warnings"]
    np.testing.assert_allclose(p,g["points"]["left"]["rim"])


def test_projection():
    info = dict(intrinsics={"rgb":{"K":[[500,0,320],[0,500,240],[0,0,1]],"coeffs":[0]*5}},
                extrinsics={"rgb":{"matrix":np.eye(4)}})
    np.testing.assert_allclose(project(info, [[.1,0,1]]), [[370,240]])
    with pytest.raises(ValueError):
        project(info, [[0,0,-1]])


@pytest.mark.parametrize("opts", [{"execute":True}, {"dry_run":False}, {"center_height_mm":.955},
                                  {"center_height_mm":True}, {"center_height_mm":float("nan")}])
def test_read_only(opts):
    service = R1ProAbilityService("dual_arm_box_pick", SimpleNamespace())
    with pytest.raises(ValueError):
        service.invoke("plan_nearest_gray_box", {"center_height_mm":955, **opts})


def test_p20_samples_and_reference():
    model = P20()
    assert model.ground == pytest.approx(-.063)
    obs = dict(tcp_frame="body_link", joints=dict(names=[],positions_rad=[]),
               tcp={},torso=dict(yaw_rad=0,pitch_rad=0))
    for side,chain in model.chains.items():
        t = fk(chain,np.zeros(8))[side+"_end_link"]
        obs["tcp"][side] = dict(position=t[:3,3],orientation=Rot.from_matrix(t[:3,:3]).as_quat())
        obs["joints"]["names"].extend(x[0] for x in chain[:-1])
        obs["joints"]["positions_rad"].extend([0.]*7)
        np.testing.assert_allclose(orientation(side)[:,0], [1,0,0])
        roll = -90 if side == "left" else 90
        np.testing.assert_allclose(orientation(side), Rot.from_euler("x",roll,degrees=True).as_matrix(),atol=1e-12)
    model.reference(obs,base())
    checks = model.evaluate(geometry(box(),955,base(),model.ground)["points"])
    assert checks["status"] == "sampled_ik_passed"
    assert [r["stage"] for r in checks["samples"]] == ["pre"]+["lower"]*10+["grasp"]*10+["lift"]*10
    assert model.evaluate(geometry(box(x=2.),955,base(),model.ground)["points"])["status"] == "ik_not_found"
    obs["tcp"]["left"]["position"][1] += .03
    with pytest.raises(ValueError,match="FK"):
        model.reference(obs,base())


def _obs_from_joints(model, q_map, torso_height=0.451):
    obs = dict(tcp_frame="body_link", joints=dict(names=[], positions_rad=[]),
               tcp={}, torso=dict(yaw_rad=-0.1664, pitch_rad=-0.0496, body_joint_m=torso_height))
    for side, chain in model.chains.items():
        q = list(q_map[side])
        t = fk(chain, [*q, 0])[side + "_end_link"]
        obs["tcp"][side] = dict(position=t[:3, 3], orientation=Rot.from_matrix(t[:3, :3]).as_quat())
        obs["joints"]["names"].extend(j[0] for j in chain[:-1])
        obs["joints"]["positions_rad"].extend(q)
    return obs


def test_lower_box_zone_and_protrusion():
    plan = geometry(box(), 955, base(), -.063)
    zone = lower_box_zone(plan, [box()], selected_index=1)
    assert zone["x_min_m"] == pytest.approx(.76 - .205)
    assert zone["z_max_m"] == pytest.approx(plan["center"][2] - .120)
    assert zone["protruding_lower_box"] is False

    protruding = dict(class_name="gray_box", index=2, center_robot=[.65, 0., -.72],
                      bounds_robot={"min": [.44, -.25, -.84], "max": [.85, .25, -.60]})
    high_other = dict(class_name="gray_box", index=3, center_robot=[.50, .50, -.10],
                      bounds_robot={"min": [.30, .25, -.20], "max": [.70, .75, .0]})
    zone2 = lower_box_zone(plan, [box(), protruding, high_other], selected_index=1)
    assert zone2["x_min_m"] == pytest.approx(.44)
    assert zone2["protruding_lower_box"] is True


def test_approach_from_live_start_passes():
    model = P20()
    b = base(model.base_z(0.451))
    obs = _obs_from_joints(model, DEFAULT_START_JOINTS, torso_height=0.451)
    model.reference(obs, b)
    plan = geometry(box(), 955, b, model.ground)
    lb = lower_box_zone(plan, [box()], selected_index=1)
    checks = model.evaluate(plan["points"], lower_box=lb, side_clearance_m=0.70,
                            min_hand_separation_m=0.40, include_approach=True)
    assert checks["status"] == "sampled_ik_passed"
    approach = checks["approach"]
    assert approach["status"] == "approach_passed"
    assert approach["mode"] == "cartesian_plan"
    assert approach["strategy"] == "cartesian_yzx_option_b"
    assert [w["name"] for w in approach["waypoints"]] == ["approach_y", "approach_z", "pre"]
    assert all(w["mode"] == "cartesian_plan" and w["frame_id"] == "body_link" for w in approach["waypoints"])
    wy, wz, wpre = approach["waypoints"]
    for side in SIDES:
        p0 = model.start_tcp[side][0]
        pre = plan["points"][side]["pre"]
        np.testing.assert_allclose(wy[side]["position"], [p0[0], pre[1], p0[2]])
        np.testing.assert_allclose(wz[side]["position"], [p0[0], pre[1], -0.34])
        np.testing.assert_allclose(wpre[side]["position"], pre)
        assert wy[side]["orientation_xyzw"] == wz[side]["orientation_xyzw"] == wpre[side]["orientation_xyzw"]
    assert len(approach["samples"]) == 30
    assert approach["min_self_gap_m"] >= 0.05
    assert approach["min_hand_separation_m"] >= 0.60
    assert approach["min_lower_box_gap_m"] >= 0.05
    assert approach["max_abs_y_m"] <= 0.60
    assert approach["max_step_rad"] <= 0.15
    # Verify seamless branch handoff between approach end and pre -> lower -> grasp -> lift.
    for side in SIDES:
        np.testing.assert_allclose(checks["pre_joints"][side], approach["end_joints"][side], atol=1e-3)


def test_approach_detects_lower_box_and_side_clearance_violations():
    model = P20()
    b = base(model.base_z(0.451))
    obs = _obs_from_joints(model, DEFAULT_START_JOINTS, torso_height=0.451)
    model.reference(obs, b)
    plan = geometry(box(), 955, b, model.ground)

    # Protruding lower obstacle directly in front of the starting gripper position.
    tight_box = dict(frame="body_link", x_min_m=0.35, z_max_m=-0.50, margin_m=0.05,
                     model_x_min_m=0.555, protruding_lower_box=True)
    checks_box = model.evaluate(plan["points"], lower_box=tight_box, side_clearance_m=0.70,
                                min_hand_separation_m=0.40, include_approach=True)
    assert checks_box["approach"]["status"] == "lower_box_collision_warning"
    assert checks_box["status"] == "approach_lower_box_collision_warning"

    # Corridor narrower than arm lateral sweep.
    lb = lower_box_zone(plan, [box()], selected_index=1)
    checks_side = model.evaluate(plan["points"], lower_box=lb, side_clearance_m=0.40,
                                 min_hand_separation_m=0.40, include_approach=True)
    assert checks_side["status"] == "side_clearance_warning"

    # Also verify evaluate_approach catches narrow side limit and hand separation limit.
    app_side = model.evaluate_approach(plan["points"], lower_box=lb, side_clearance_m=0.45)
    assert app_side["status"] == "side_clearance_warning"
    app_sep = model.evaluate_approach(plan["points"], lower_box=lb,
                                      side_clearance_m=0.70, min_hand_separation_m=0.75)
    assert app_sep["status"] == "hand_separation_warning"


@pytest.mark.parametrize("bad_side", [0.2, 2.5, True, float("nan")])
def test_invalid_side_clearance_rejected(bad_side):
    service = R1ProAbilityService("dual_arm_box_pick", SimpleNamespace())
    with pytest.raises(ValueError):
        service.invoke("plan_nearest_gray_box", {"center_height_mm": 955, "side_clearance_m": bad_side})


def test_commissioning_stage_builders_and_diagnostics():
    from galaxea_r1pro_0.abilities.dual_arm_box_pick.commissioning import (
        build_pick_stages, build_retreat_stages, joint_limit_margins, pose_delta)

    model = P20()
    b = base(model.base_z(0.451))
    obs = _obs_from_joints(model, DEFAULT_START_JOINTS, torso_height=0.451)
    model.reference(obs, b)
    plan = geometry(box(), 955, b, model.ground)
    lb = lower_box_zone(plan, [box()], selected_index=1)
    checks = model.evaluate(plan["points"], lower_box=lb, side_clearance_m=0.70,
                            min_hand_separation_m=0.40, include_approach=True)
    plan["approach"] = checks["approach"]
    orient = {s: Rot.from_matrix(orientation(s)).as_quat(canonical=True).tolist() for s in SIDES}
    fake_report = {"plan": plan, "orientation_xyzw": orient}

    stages = build_pick_stages(fake_report, approach_speed=0.05, grasp_speed=0.04)
    assert [s["name"] for s in stages] == [
        "open_grippers", "approach_y", "approach_z", "pre_mid", "pre",
        "lower", "grasp", "close_grippers", "lift",
    ]
    assert build_pick_stages(fake_report, split_pre=False, include_gripper=False)[-1]["name"] == "lift"
    assert len(build_pick_stages(fake_report, split_pre=False, include_gripper=False)) == 6

    retreat = build_retreat_stages(fake_report)
    assert [s["name"] for s in retreat] == [
        "retreat_lower", "retreat_pre", "retreat_pre_mid",
        "retreat_approach_z", "retreat_approach_y", "retreat_start_joints",
    ]
    assert retreat[-1]["role"] == "joint_control"

    delta = pose_delta([0.75, 0.28, -0.28], orient["left"], [0.75, 0.26, -0.28], orient["left"])
    assert delta["dxyz_mm"] == [0.0, 20.0, 0.0]
    assert delta["pos_err_mm"] == 20.0
    assert delta["rot_err_deg"] == 0.0

    margins = joint_limit_margins(model, DEFAULT_START_JOINTS)
    assert margins["left"]["min_soft_margin_rad"] >= 0.0
    assert margins["left"]["min_hard_margin_rad"] > 0.0
    assert margins["right"]["min_soft_margin_rad"] >= 0.0
    assert margins["right"]["min_hard_margin_rad"] > 0.0


def test_symmetric_end_link_compensation():
    from galaxea_r1pro_0.abilities.dual_arm_box_pick.kinematics import NOMINAL_END_LOCAL_M

    model = P20()
    b = base(model.base_z(0.451))
    obs = _obs_from_joints(model, DEFAULT_START_JOINTS, torso_height=0.451)
    model.reference(obs, b)
    plan = geometry(box(), 955, b, model.ground)
    comp_pts, meta = model.compensate_points(plan["points"])
    assert meta["enabled"] is True
    # Right calibrated end_joint is shifted +25.7 mm in local +Y -> +25.7 mm in body +Z under R_grasp.
    assert meta["body_offset_m"]["right"][2] == pytest.approx(0.0256918448, abs=1e-5)
    assert meta["body_offset_m"]["left"][2] == pytest.approx(0.0025554767, abs=1e-5)
    for side in SIDES:
        np.testing.assert_allclose(comp_pts[side]["rim"], plan["points"][side]["rim"])

    lb = lower_box_zone(plan, [box()], selected_index=1)
    z_offsets = {s: meta["body_offset_m"][s][2] for s in SIDES}
    checks = model.evaluate(comp_pts, lower_box=lb, side_clearance_m=0.70,
                            min_hand_separation_m=0.40, include_approach=True, z_offsets=z_offsets)
    assert checks["status"] == "sampled_ik_passed"
    assert checks["approach"]["status"] == "approach_passed"

    nominal = np.asarray(NOMINAL_END_LOCAL_M, dtype=float)
    wps = {w["name"]: w for w in checks["approach"]["waypoints"]}
    for stage in ("approach_z", "pre"):
        sym = {}
        for side in SIDES:
            f = fk(model.chains[side], [*wps[stage]["joints"][side], 0])
            wp = f[side + "_wrist_pitch_link"]
            sym[side] = wp[:3, :3] @ nominal + wp[:3, 3]
        assert abs(sym["left"][2] - sym["right"][2]) < 0.002
        if stage == "pre":
            assert abs(sym["left"][0] - sym["right"][0]) < 0.002
