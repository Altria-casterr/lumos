"""Box dimensions in metres. All output coordinates are in body_link."""
import numpy as np

SIDES = ("left", "right")
SIZE = np.array([.410, .530, .240])
PRE_OUTSIDE_Y = .100
PRE_HEIGHT_Z = .200
LOWER_DROP = .060
GRASP_INWARD = .060
TCP_DROP = PRE_HEIGHT_Z - LOWER_DROP
GRASP_OUTSIDE_Y = PRE_OUTSIDE_Y - GRASP_INWARD
APPROACH = PRE_OUTSIDE_Y
PRE_CLEARANCE = LOWER_DROP
LIFT = .100


def select(objects):
    candidates = []
    for obj in objects:
        if obj["class_name"] != "gray_box":
            continue
        center = np.asarray(obj["center_robot"], float)
        if center.shape != (3,) or not np.isfinite(center).all():
            raise ValueError("Invalid gray_box cloud")
        candidates.append(dict(obj, distance_xy_m=float(np.linalg.norm(center[:2]))))
    return sorted(candidates, key=lambda row: (row["distance_xy_m"], row["index"]))


def geometry(target, height_mm, base, ground_offset):
    if type(height_mm) not in (int, float) or not 120 <= height_mm <= 3000:
        raise ValueError("center_height_mm must be the box centre above floor in mm (120..3000)")
    if (base["source_frame"], base["target_frame"]) != ("base_link", "body_link"):
        raise ValueError("Expected base_link to body_link")
    t = np.asarray(base["matrix"], float)
    if (t.shape != (4, 4) or not np.isfinite(t).all() or
            not np.allclose(t[:3, 2], [0, 0, 1], atol=1e-6)):
        raise ValueError("Expected upright base")
    ground_z = float(t[2, 3] + ground_offset)
    x, y, measured_z = target["center_robot"]
    center_z = ground_z + height_mm * .001
    rim_z = float(center_z + SIZE[2] / 2)
    half = float(SIZE[1] / 2)
    points = {}
    for side, sign in zip(SIDES, (1, -1)):
        edge = y + sign * half
        pre_y = edge + sign * PRE_OUTSIDE_Y
        grasp_y = pre_y - sign * GRASP_INWARD
        pre_z = rim_z + PRE_HEIGHT_Z
        tcp_z = pre_z - LOWER_DROP
        points[side] = dict(rim=[x, edge, rim_z],
                            pre=[x, pre_y, pre_z],
                            lower=[x, pre_y, tcp_z],
                            grasp=[x, grasp_y, tcp_z],
                            lift=[x, grasp_y, tcp_z + LIFT])
    bounds = target["bounds_robot"]
    span = np.asarray(bounds["max"]) - np.asarray(bounds["min"])
    warnings = []
    if abs(measured_z - center_z) > .05:
        warnings.append("depth_center_height_disagreement")
    if np.any(abs(span[:2] - SIZE[:2]) > .06):
        warnings.append("visible_extent_disagreement")
    if x <= 0:
        warnings.append("target_behind_body")
    return dict(frame="body_link", pregrasp_version=2, pre_clearance_m=PRE_CLEARANCE,
                lower_drop_m=LOWER_DROP, grasp_inward_m=GRASP_INWARD, grasp_outside_y_m=GRASP_OUTSIDE_Y,
                size_xyz_m=SIZE.tolist(), floor_z_m=ground_z,
                center_height_mm=height_mm, center=[x, y, center_z], tcp_drop_m=TCP_DROP,
                visible_extent_m=span.tolist(), depth_center_delta_z_m=measured_z-center_z,
                points=points, warnings=warnings)


def check_rims(plan, cloud):
    """Independent depth diagnostic near each target. Never moves the target."""
    cloud = np.asarray(cloud, float).reshape(-1, 3)
    plan["rim_checks"] = {}
    for side in SIDES:
        p = np.asarray(plan["points"][side]["rim"])
        # Top band only. The vertical side wall and the floor are not the lip.
        local = cloud[np.all(abs(cloud-p) < [.045, .035, .065], axis=1)]
        if len(local):
            top = np.percentile(local[:, 2], 90)
            local = local[abs(local[:, 2] - top) <= .006]
        check = dict(samples=len(local))
        plan["rim_checks"][side] = check
        if len(local) < 35:
            plan["warnings"].append(side+"_rim_insufficient_depth")
            continue
        delta = np.median(local, axis=0) - p
        check.update(depth_minus_model_z_m=float(delta[2]), depth_minus_model_y_m=float(delta[1]))
        if np.max(abs(delta[1:])) > .010:
            plan["warnings"].append(side+"_rim_depth_disagreement")


def lower_box_zone(plan, candidates=None, *, selected_index=None, margin_m=.05):
    """Modeled keep-out half-space {x >= x_min_m, z <= z_max_m} for lower-layer boxes."""
    if type(margin_m) not in (int, float) or not 0 <= margin_m <= .5:
        raise ValueError("margin_m must be in [0, 0.5]")
    x_center, _, z_center = plan["center"]
    model_x_min = float(x_center - SIZE[0] / 2)
    z_max = float(z_center - SIZE[2] / 2)
    x_min = model_x_min
    for obj in candidates or ():
        if selected_index is not None and obj.get("index") == selected_index:
            continue
        bounds = obj.get("bounds_robot") or {}
        lo = bounds.get("min")
        if not lo or len(lo) != 3 or not np.isfinite(lo).all():
            continue
        if lo[2] < z_max + .05 and lo[0] > 0:
            x_min = min(x_min, float(lo[0]))
    return dict(frame="body_link", x_min_m=x_min, z_max_m=z_max, margin_m=float(margin_m),
                model_x_min_m=model_x_min, protruding_lower_box=bool(x_min < model_x_min - 1e-6))


def project(info, xyz):
    import cv2
    rgb = info["intrinsics"]["rgb"]
    t = np.asarray(info["extrinsics"]["rgb"]["matrix"])
    cam = (np.asarray(xyz, float) - t[:3, 3]) @ t[:3, :3]
    if np.any(cam[..., 2] <= 0):
        raise ValueError("Point behind camera")
    uv = cv2.projectPoints(cam.reshape(-1, 3), np.zeros(3), np.zeros(3),
                           np.asarray(rgb["K"], float), np.asarray(rgb["coeffs"], float))[0]
    return uv.reshape(-1, 2)
