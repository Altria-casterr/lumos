"""P20 wrist force observations. Raw bus values never replace a compensated wrench."""
from math import isfinite

SIDES = ("left", "right")
ORDER = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"]
FIELDS = ("force_x", "force_y", "force_z", "torque_x", "torque_y", "torque_z")


def _six(row):
    if not isinstance(row, (tuple, list)) or len(row) != 6:
        return None
    if not all(type(v) in (int, float) and isfinite(v) for v in row):
        return None
    return list(row)


def status(raw):
    enabled = raw.get("force_enabled") is True
    calibration = raw.get("calibration", {})
    age = raw.get("age_s")
    buses = {name: _six(v) for name, v in raw.get("raw_buses", {}).items()}
    result = dict(stamp=raw.get("status_stamp", raw.get("stamp")), stamp_ns=raw.get("status_stamp_ns"),
                  source="/sdk/status", enabled=enabled, calibration=calibration, age_at_read_s=age,
                  raw_validity=None, raw_frame=None, raw_hal={}, raw_buses=buses, order=list(ORDER),
                  frame="per_arm_sensor", torque_origin="sensor_origin",
                  force_unit="N", torque_unit="N*m", real_fk_valid=raw.get("real_fk_valid"))
    for i, side in enumerate(SIDES, 1):
        bus = f"bus{i}"
        values = _six(raw.get("raw_wrench", {}).get(side, buses.get(bus)))
        result["raw_hal"][side] = values
        wrench = _six(raw.get("compensated", {}).get(side))
        reasons = []
        if not enabled:
            reasons.append("compensation_disabled")
            if calibration.get("present") is False:
                reasons.append("calibration_missing")
            elif calibration.get("readable") is False:
                reasons.append("calibration_unreadable")
        if raw.get(side + "_valid") is not True:
            reasons.append("vendor_invalid")
        elif wrench is None:
            reasons.append("invalid_wrench")
        if raw.get("real_fk_valid") is not True:
            reasons.append("invalid_fk")
        if raw.get("communication_timeouts", 0):
            reasons.append("communication_timeout")
        if type(age) not in (int, float) or not -.03 <= age <= .2:
            reasons.append("stale_feedback")
        raw_state = "missing_or_invalid" if values is None else ("nonzero" if any(values) else "all_zero")
        result[side] = dict(valid=not reasons, reasons=reasons, raw_bus=bus, raw_state=raw_state,
                            wrench=None if reasons else wrench)
    result["available"] = all(result[s]["valid"] for s in SIDES)
    return result


def read_compensated(raw, axis):
    if axis not in (*SIDES, "both"):
        raise ValueError("Expected left, right or both")
    report = status(raw)
    sides = SIDES if axis == "both" else (axis,)
    errors = [s + "=" + ",".join(report[s]["reasons"]) for s in sides if not report[s]["valid"]]
    if errors:
        raise RuntimeError("No valid compensated force feedback: " + " ".join(errors))
    return {s+"_arm": dict(zip(FIELDS, report[s]["wrench"])) for s in sides}


def diagnostics(series):
    frames = series["samples"]
    times = [f["status_stamp_ns"] for f in frames]
    if len(times) < 2 or any(b <= a for a,b in zip(times, times[1:])):
        raise ValueError("Force diagnostic requires distinct increasing timestamps")
    last = status(dict(frames[-1], calibration=series["calibration"]))
    last.update(sample_count=len(times), start_stamp_ns=times[0],
                observed_hz=round((len(times)-1)*1e9/(times[-1]-times[0]),2),
                max_gap_ms=max(b-a for a,b in zip(times,times[1:]))/1e6)
    reports = [status(f) for f in frames]
    for side in SIDES:
        rows = [r["raw_hal"][side] for r in reports if r["raw_hal"][side] is not None]
        changes = len(set(map(tuple, rows)))
        good = [r[side]["wrench"] for r in reports if r[side]["valid"]]
        if len(rows) != len(times):
            state = "incomplete"
        elif not any(map(any, rows)):
            state = "all_zero"
        else:
            state = "varying" if changes > 1 else "constant_nonzero"
        last[side]["window"] = dict(raw_state=state, raw_complete=len(rows),
            raw_nonzero=sum(map(any, rows)), raw_distinct=changes, valid_count=len(good),
            raw_span=[max(v)-min(v) for v in zip(*rows)] if rows else None,
            compensated_mean=[sum(v)/len(v) for v in zip(*good)] if good else None)
    return last
