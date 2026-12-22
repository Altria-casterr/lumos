"""Independent tests for P20 force validity, diagnostics and Ability routing."""
import json
from pathlib import Path
from unittest.mock import patch
import pytest
from galaxea_r1pro import RobotProfile, R1ProSDK
from galaxea_r1pro.galaxea_r1pro_0.backends import mos_backend, mos_force
from galaxea_r1pro_0.service.ability_service import R1ProAbilityService


def sample(i=0, **updates):
    data = dict(status_stamp=1.+i/100, status_stamp_ns=10**9+i*10**7,
                age_s=.002, real_fk_valid=True, force_enabled=True,
                left_valid=True, right_valid=True, communication_timeouts=0,
                raw_wrench={"left":[float(i)]*6,"right":[0.]*6},
                compensated={"left":[1.,2.,3.,4.,5.,6.],"right":[0.]*6})
    return dict(data, **updates)


@pytest.fixture
def ability():
    path = Path(__file__).resolve().parents[4]/"mos_sdk/src/galaxea_r1pro/configs/mos2-real.json"
    with patch.object(mos_backend,"MosClient") as client, R1ProSDK.open(RobotProfile.load(path)) as sdk:
        yield R1ProAbilityService("robot_observation",sdk), client.return_value.request


def test_single_side_and_bilateral(ability):
    s, request = ability
    request.return_value = sample(right_valid=False)
    r = s.invoke("get_sensors_state",dict(observation="force_data",axis="left"))
    value = r["observations"][0]["data"]
    assert list(value) == ["left_arm"]
    assert value["left_arm"]["force_z"] == 3.
    assert value["left_arm"]["torque_z"] == 6.
    with pytest.raises(RuntimeError, match="right=vendor_invalid"):
        s.sdk.sensors.get_force_data()
    with pytest.raises(ValueError):
        s.sdk.sensors.get_force_data("unknown")


@pytest.mark.parametrize("fields,reason", [
    (dict(force_enabled=False),"compensation_disabled"),
    (dict(age_s=.3),"stale_feedback"),
    (dict(age_s=-.1),"stale_feedback"),
    (dict(age_s=None),"stale_feedback"),
    (dict(real_fk_valid=False),"invalid_fk"),
    (dict(communication_timeouts=1),"communication_timeout"),
    (dict(left_valid=False),"vendor_invalid"),
    (dict(compensated={"left":[float("nan")]*6}),"invalid_wrench"),
    (dict(compensated={"left":[1.]*5}),"invalid_wrench"),
])
def test_invalid_feedback_cannot_escape(fields,reason):
    raw = sample(1,**fields)
    result = mos_force.status(raw)
    assert result["left"]["wrench"] is None
    assert reason in result["left"]["reasons"]
    json.dumps(result,allow_nan=False)
    with pytest.raises(RuntimeError,match=reason):
        mos_force.read_compensated(raw,"left")


def test_partial_raw_and_zero_are_distinct():
    raw = sample(raw_wrench={"left":[0.]*5,"right":[0.]*6},force_enabled=False,
                 calibration=dict(present=False))
    r = mos_force.status(raw)
    assert r["left"]["raw_state"]=="missing_or_invalid" and r["right"]["raw_state"]=="all_zero"
    assert "calibration_missing" in r["right"]["reasons"]
    assert not r["available"] and r["raw_validity"] is None
    assert mos_force.read_compensated(sample(),"right")["right_arm"]["force_x"]==0.


def test_reader_window(ability):
    s, request = ability
    request.return_value = dict(samples=[sample(i,right_valid=False) for i in range(3)],calibration={})
    r = s.invoke("get_sensors_state",dict(observation="force_diagnostics",samples=3))["observations"][0]["data"]
    request.assert_called_with("obs_force_series",count=3)
    assert r["observed_hz"]==100 and r["max_gap_ms"]==10
    assert r["left"]["window"]["raw_state"]=="varying"
    assert r["right"]["window"]["raw_state"]=="all_zero"
    assert r["left"]["window"]["valid_count"]==3
    assert r["right"]["window"]["compensated_mean"] is None
    for n in (True,1,301,2.5):
        with pytest.raises(ValueError):
            s.sdk.sensors.get_force_diagnostics(n)
    with pytest.raises(ValueError):
        mos_force.diagnostics(dict(samples=[sample(),sample()],calibration={}))


def test_joint_effort_reorders_by_name_and_never_supplies_wrench(ability):
    s, request = ability
    keys=[f"{side}_{j}_joint" for side in ("left","right") for j in mos_backend.ARM]
    raw=sample(names=keys[::-1], positions=[0.]*14, velocities=[.01]*14,
               efforts=list(range(14)), joint_stamp_ns=10**9, force_enabled=False)
    request.return_value=raw
    r=s.invoke("get_sensors_state",dict(observation="joint_feedback"))["observations"][0]["data"]
    assert r["efforts_nm"]==list(range(14))[::-1]
    assert r["names"]==keys
    raw["names"].extend(["right_gripper_joint", "left_gripper_joint"])
    raw["positions"].extend([0.,0.])
    raw["efforts"].extend([.5,-.1])
    assert s.sdk.sensors.get_joint_feedback()["gripper_efforts_nm"]=={"left":-.1,"right":.5}
    raw["efforts"]=[]
    assert s.sdk.sensors.get_joint_feedback()["efforts_nm"] is None
    with pytest.raises(RuntimeError):
        s.sdk.sensors.get_force_data()
    raw["joint_stamp_ns"]+=20000001
    with pytest.raises(ValueError,match="20 ms"):
        s.sdk.sensors.get_arm_feedback()
