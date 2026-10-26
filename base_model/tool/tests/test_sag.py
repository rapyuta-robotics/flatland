"""The yaw-sag, v-gain and odometry-scale terms: defaults change nothing (bit for bit), the formula, the windows, every
output path, the parameter file and the shared vectors. All values are made up."""
import json
import math
from pathlib import Path

import numpy as np
import pytest

from flatland_base_model_tool import params, stepper, vectors
from limits import LIMITED, WHEEL_BASE

VECTORS = Path(__file__).resolve().parents[2] / "test_vectors" / "stepper_sag.json"
MAIN_VECTORS = Path(__file__).resolve().parents[2] / "test_vectors" / "stepper.json"
SAG = {"yaw_k0": 0.02, "yaw_kshort": 0.3, "yaw_klong": 0.25}
DEFAULTS = {"yaw_k0": 0.0, "yaw_kshort": 0.0, "yaw_klong": 0.0, "v_scale": 1.0, "odometry_scale": 1.0}


def run(values, v, w, dt=0.02):
    return stepper.run(stepper.vector({**LIMITED, **values}), v, w, dt)


def ramp(n=200):
    t = np.arange(n) * 0.02
    return np.where(t < 2.0, 1.0 * np.minimum(t, 1.0), 0.0), np.where(t < 3.0, 1.2, 0.0)


def test_defaults_are_no_effect_values():
    assert stepper.OPTIONAL_DEFAULTS == DEFAULTS
    p = stepper.vector(LIMITED)
    assert [p[stepper.P_YK0], p[stepper.P_YKS], p[stepper.P_YKL], p[stepper.P_VSCALE], p[stepper.P_ODOM]] == [0, 0, 0, 1, 1]


@pytest.mark.parametrize("name", list(vectors.PARAM_SETS))
def test_defaults_are_bit_identical_to_the_recorded_vectors(name):
    """The recorded stepper.json predates the terms: every case must come out EXACTLY equal, with the terms absent and
    with the defaults given explicitly."""
    doc = json.loads(MAIN_VECTORS.read_text())
    cases = [c for c in doc["cases"] if c["name"].startswith(name + "/")]
    assert cases
    for case in cases:
        base = vectors.decode_params(case["params"])
        for values in (base, {**base, **DEFAULTS}):
            ov, ow = stepper.run(stepper.vector(values), case["cmd_v"], case["cmd_w"], case["dt"])
            assert np.array_equal(ov, np.array(case["out_v"])), case["name"]
            assert np.array_equal(ow, np.array(case["out_w"])), case["name"]


def test_wheel_and_cap_vectors_are_bit_identical_too():
    for fname in ("stepper_wheel.json", "stepper_cap.json"):
        doc = json.loads((MAIN_VECTORS.parent / fname).read_text())
        for case in doc["cases"]:
            ov, ow = stepper.run(stepper.vector(vectors.decode_params(case["params"])), case["cmd_v"], case["cmd_w"], case["dt"])
            assert np.array_equal(ov, np.array(case["out_v"])) and np.array_equal(ow, np.array(case["out_w"])), case["name"]


def test_sag_factor_formula():
    """A step from rest at step 0: dv_0.2 and dv_0.6 are both the step size until the windows pass."""
    n = 60
    v = np.ones(n)
    w = np.ones(n)
    _, ow0 = run({"yaw_scale": 1.0}, v, w)
    _, ow = run({"yaw_scale": 1.0, **SAG}, v, w)
    f = ow[:n] / ow0[:n]
    # steps 0..9: the command 10 steps ago is 0 (before the start): dv_0.2 = 1, dv_0.6 = 1
    assert f[5] == pytest.approx(1 + 0.02 - 0.3 - 0.25)
    # steps 10..29: command 10 steps ago is 1 (dv_0.2 = 0); 30 steps ago still before start (dv_0.6 = 1)
    assert f[10] == pytest.approx(1 + 0.02 - 0.25)
    assert f[29] == pytest.approx(1 + 0.02 - 0.25)
    # from step 30 on, both differences are 0: factor 1 + yaw_k0
    assert f[30] == pytest.approx(1.02)
    assert f[59] == pytest.approx(1.02)


def test_window_lengths_are_floor_t_over_dt_plus_half():
    assert stepper.sag_steps(0.2, 0.02) == 10 and stepper.sag_steps(0.6, 0.02) == 30
    assert stepper.sag_steps(0.2, 0.04) == 5 and stepper.sag_steps(0.6, 0.04) == 15
    assert stepper.sag_steps(0.2, 0.08) == 3 and stepper.sag_steps(0.6, 0.08) == 8


def test_sag_uses_the_undelayed_command_not_the_delayed_one():
    v = np.zeros(120)
    v[40:] = 1.0
    w = np.ones(120)
    _, ow0 = run({"delay_s": 0.1, "yaw_scale": 1.0}, v, w)
    _, ow = run({"delay_s": 0.1, "yaw_scale": 1.0, "yaw_kshort": 0.5}, v, w)
    with np.errstate(invalid="ignore"):
        f = ow / ow0
    # the dip starts at the command change (step 40), not 5 steps later
    assert f[39] == pytest.approx(1.0)
    assert f[40] == pytest.approx(0.5)
    assert f[49] == pytest.approx(0.5)
    assert f[50] == pytest.approx(1.0)


def test_factor_floors_at_zero():
    v = np.zeros(60)
    v[10:] = 2.0
    _, ow = run({"yaw_scale": 1.0, "yaw_kshort": 1.0, "yaw_klong": 1.0}, v, np.ones(60))
    assert ow[12] == 0.0
    assert (ow >= 0.0).all()


def test_sag_applies_to_the_yaw_output_only_and_not_to_the_state():
    v, w = ramp()
    ov0, ow0 = run({}, v, w)
    ov, ow = run(SAG, v, w)
    assert np.array_equal(ov, ov0)           # the linear output is untouched by the sag
    assert not np.array_equal(ow, ow0)
    # the yaw state is not fed back: after the windows, the factor is the constant 1 + yaw_k0 and the shaped w is the same
    assert ow[90] != 0.0 and ow[90] == ow0[90] * (1 + SAG["yaw_k0"])


def test_v_scale_is_a_gain_on_the_linear_output_only():
    v, w = ramp()
    ov0, ow0 = run({}, v, w)
    ov, ow = run({"v_scale": 0.98}, v, w)
    assert np.array_equal(ov, ov0 * 0.98)
    assert np.array_equal(ow, ow0)


@pytest.mark.parametrize("extra", [{"wheel_base_m": WHEEL_BASE}, {"wheel_base_m": WHEEL_BASE, "wheel_acc_max": 1.3}])
def test_the_factor_and_gain_apply_on_the_wheel_paths_too(extra):
    v, w = ramp()
    ov0, ow0 = run(extra, v, w)
    ov, ow = run({**extra, **SAG, "v_scale": 0.97}, v, w)
    _, ows = run({**extra, **SAG}, v, w)
    assert np.array_equal(ov, ov0 * 0.97)
    assert not np.array_equal(ow, ow0)
    # the same factor as on the axis path
    _, ow_axis0 = run({}, v, w)
    _, ow_axis = run(SAG, v, w)
    f_axis = np.divide(ow_axis, ow_axis0, out=np.ones_like(ow_axis), where=ow_axis0 != 0)
    f_wheel = np.divide(ows, ow0, out=np.ones_like(ows), where=ow0 != 0)
    both = (ow_axis0 != 0) & (ow0 != 0)
    assert np.allclose(f_axis[both], f_wheel[both], atol=1e-9)


@pytest.mark.parametrize("bad, text", [
    ({"yaw_k0": math.nan}, "NaN"), ({"yaw_k0": math.inf}, "yaw_k0"),
    ({"yaw_kshort": -0.1}, "yaw_kshort"), ({"yaw_klong": -0.1}, "yaw_klong"),
    ({"yaw_klong": math.inf}, "yaw_klong"),
    ({"v_scale": 0.0}, "v_scale"), ({"v_scale": -1.0}, "v_scale"), ({"v_scale": math.inf}, "v_scale"),
    ({"odometry_scale": 0.0}, "odometry_scale"), ({"odometry_scale": math.inf}, "odometry_scale"),
])
def test_validation(bad, text):
    with pytest.raises(ValueError, match=text):
        stepper.validate_params({**LIMITED, **bad})


def test_a_negative_yaw_k0_is_allowed():
    stepper.validate_params({**LIMITED, "yaw_k0": -0.05})


def test_parameter_file_round_trip_keeps_only_non_default_terms(tmp_path):
    doc = params.make("t", {**LIMITED, **DEFAULTS}, 0.02, {})
    assert set(doc["parameters"]) == set(stepper.PARAM_NAMES)
    doc = params.make("t", {**LIMITED, **SAG, "v_scale": 0.97, "odometry_scale": 0.99}, 0.02, {})
    assert {"yaw_k0", "yaw_kshort", "yaw_klong", "v_scale", "odometry_scale"} <= set(doc["parameters"])
    path = tmp_path / "t.yaml"
    params.save(doc, path)
    again = params.load(path)
    assert again["parameters"]["odometry_scale"] == 0.99
    assert np.array_equal(stepper.vector(again["parameters"]), stepper.vector(doc["parameters"]))


def test_odometry_scale_does_not_change_the_stepper():
    v, w = ramp()
    assert np.array_equal(run({"odometry_scale": 0.9}, v, w)[0], run({}, v, w)[0])
    assert np.array_equal(run({"odometry_scale": 0.9}, v, w)[1], run({}, v, w)[1])


def test_sag_vectors_file_is_current_and_matches():
    on_disk = json.loads(VECTORS.read_text())
    assert on_disk == json.loads(json.dumps(vectors.generate_sag()))
    assert len(on_disk["cases"]) == 120
    for case in on_disk["cases"]:
        p = stepper.vector(vectors.decode_params(case["params"]))
        ov, ow = stepper.run(p, case["cmd_v"], case["cmd_w"], case["dt"])
        assert np.max(np.abs(ov - case["out_v"])) <= on_disk["tolerance"], case["name"]
        assert np.max(np.abs(ow - case["out_w"])) <= on_disk["tolerance"], case["name"]
