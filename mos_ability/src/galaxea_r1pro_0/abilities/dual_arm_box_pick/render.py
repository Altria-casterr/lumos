"""Overlay calculated reference points on the original D457 observation."""
import cv2
import numpy as np
from .geometry import project, SIZE, SIDES

COLORS = dict(center=(255,255,255), pre=(255,217,56), grasp=(35,162,255),
              lower=(255,150,94), lift=(104,237,63), rim=(222,122,255))
BLACK = (29,23,15)


def label(im, text, p, color, scale=.54):
    for width, ink in ((5, BLACK), (1, color)):
        cv2.putText(im, text, tuple(p), cv2.FONT_HERSHEY_SIMPLEX, scale, ink, width, cv2.LINE_AA)


def overlay(bgr, mask, info, plan, candidates):
    h, w = bgr.shape[:2]
    im = cv2.copyMakeBorder(bgr, 0, 148, 0, 0, cv2.BORDER_CONSTANT, value=BLACK)
    def pixels(pts):
        return np.rint(project(info, pts)).astype(np.int32)

    contour = cv2.findContours(np.uint8(mask), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    cv2.drawContours(im, contour, -1, (240,206,0), 2, cv2.LINE_AA)
    for i, obj in enumerate(candidates):
        x, y = np.rint(obj["box_xyxy"][:2]).astype(int)
        label(im, f"B{i+1}  {obj['distance_xy_m']:.3f} m", (x, max(24, y-8)),
              COLORS["pre"] if not i else (225,225,225))
    c = np.asarray(plan["center"])
    corners = c + SIZE/2 * np.array([[-1,1,1], [1,1,1], [1,-1,1], [-1,-1,1]])
    cv2.polylines(im, [pixels(corners)], True, COLORS["rim"], 2, cv2.LINE_AA)
    center = pixels([c])[0]
    cv2.drawMarker(im, center, BLACK, cv2.MARKER_CROSS, 25, 5)
    cv2.drawMarker(im, center, COLORS["center"], cv2.MARKER_CROSS, 25, 2)
    label(im, "C", center+(12,-6), COLORS["center"])
    for side in SIDES:
        pts = plan["points"][side]
        uv = dict(zip(pts, pixels(list(pts.values()))))
        for a, b in (("pre","lower"),("lower","grasp"),("grasp","lift"),("grasp","rim")):
            cv2.line(im, uv[a], uv[b], BLACK, 4, cv2.LINE_AA)
            cv2.line(im, uv[a], uv[b], COLORS[b], 2, cv2.LINE_AA)
        for name, p in uv.items():
            color = COLORS[name]
            cv2.circle(im, p, 9, BLACK, -1, cv2.LINE_AA)
            cv2.circle(im, p, 6, color, -1, cv2.LINE_AA)
            dx = -86 if side=="left" else 12
            if name=="pre":
                dx = -80 if side=="left" else 12
            label(im, side[0].upper()+":"+name, p+(dx,5), color)
            if not (0 <= p[0] < w and 0 <= p[1] < h):
                plan["warnings"].append(side+"_"+name+"_out_of_frame")
    label(im, "B1   /   nearest gray_box    |    body_link    |    metres    |    READ ONLY",
          (24,h+32), COLORS["center"], .66)
    for x, key, text in [(24,"pre","Pre-grasp TCP"),(239,"lower","Lower TCP"),
                         (442,"grasp","Grasp TCP"),(640,"lift","Lift TCP"),(818,"rim","Modelled rim / finger contact")]:
        cv2.circle(im, (x+6,h+64), 6, COLORS[key], -1, cv2.LINE_AA)
        label(im, text, (x+22,h+70), COLORS[key], .56)
    label(im, "C   (%.3f, %+.3f, %+.3f)     |    410 x 530 x 240 mm    |    centre above floor  %.0f mm" %
          (*c, plan["center_height_mm"]), (24,h+100), COLORS["center"], .56)
    deltas = [plan["rim_checks"][s].get("depth_minus_model_z_m") for s in SIDES]
    notes = "     ".join(k + (" n/a" if v is None else f" {v*1000:+.0f} mm")
                         for k, v in zip(("Left", "Right"), deltas))
    label(im, "Rim depth minus model Z    |    "+notes+"     |     "+(
          "CHECK ALIGNMENT" if plan["warnings"] else "Preview only"),
          (24,h+131), COLORS["grasp"], .56)
    return im
