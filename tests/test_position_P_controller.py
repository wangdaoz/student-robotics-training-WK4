"""Tests for src/position_P_controller.py.

Run from the repository root:
    python -m pytest tests/test_position_P_controller.py -v

Three groups:
1. bounded_control  - pure math, no MuJoCo.
2. control_bounds / validate_target - a tiny model written inline, so the
   tests do not depend on the Berkeley files.
3. Berkeley model checks - skipped automatically if the model is not present.
"""
import math
import os

import mujoco
import pytest

from src.position_P_controller import (
    MODEL_PATH,
    JointCommandError,
    bounded_control,
    control_bounds,
    load_model,
    validate_target,
)

# ----------------------------------------------------------------------------
# 1. bounded_control: P / PD law with clipping
# ----------------------------------------------------------------------------

# Wide bounds so the control is not clipped unless a test wants it to be.
WIDE = (-100.0, 100.0)

def test_positive_error_gives_positive_control():
    u, u_raw, error = bounded_control(target=0.5, position=0.2, velocity=0.0,
                                      Kp=10.0, Kd=0.0, u_lo=WIDE[0], u_hi=WIDE[1])
    assert error == pytest.approx(0.3)
    assert u == pytest.approx(3.0)        # Kp * error
    assert u == u_raw                     # not clipped

def test_negative_error_gives_negative_control():
    u, _, error = bounded_control(0.0, 0.4, 0.0, 10.0, 0.0, *WIDE)
    assert error == pytest.approx(-0.4)
    assert u == pytest.approx(-4.0)


def test_zero_error_and_zero_velocity_gives_zero_control():
    u, u_raw, error = bounded_control(0.25, 0.25, 0.0, 10.0, 1.0, *WIDE)
    assert (u, u_raw, error) == (0.0, 0.0, 0.0)

def test_negative_error_gives_negative_control():
    u, _, error = bounded_control(0.0, 0.4, 0.0, 10.0, 0.0, *WIDE)
    assert error == pytest.approx(-0.4)
    assert u == pytest.approx(-4.0)


def test_zero_error_and_zero_velocity_gives_zero_control():
    u, u_raw, error = bounded_control(0.25, 0.25, 0.0, 10.0, 1.0, *WIDE)
    assert (u, u_raw, error) == (0.0, 0.0, 0.0)

TINY_MJCF = """
<mujoco>
  <compiler angle="radian"/>  <!-- MJCF default is degrees -->
  <worldbody>
    <body name="link">
      <joint name="hinge" type="hinge" axis="0 1 0" limited="true" range="-1 1"/>
      <geom type="capsule" size="0.02" fromto="0 0 0 0.2 0 0" mass="0.1"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="ctrl_limited"  joint="hinge" ctrllimited="true" ctrlrange="-2 2"/>
    <motor name="force_limited" joint="hinge" gear="2" forcelimited="true" forcerange="-3 3"/>
    <motor name="unlimited"     joint="hinge"/>
  </actuator>
</mujoco>
"""


@pytest.fixture(scope="module")
def tiny_model():
    return mujoco.MjModel.from_xml_string(TINY_MJCF)


def act(model, name):
    return model.actuator(name).id


def test_bounds_use_user_limit_when_actuator_is_unlimited(tiny_model):
    assert control_bounds(tiny_model, act(tiny_model, "unlimited"), 10.0) == (-10.0, 10.0)


def test_bounds_are_narrowed_by_ctrlrange(tiny_model):
    assert control_bounds(tiny_model, act(tiny_model, "ctrl_limited"), 10.0) == (-2.0, 2.0)


def test_user_limit_wins_when_smaller_than_ctrlrange(tiny_model):
    assert control_bounds(tiny_model, act(tiny_model, "ctrl_limited"), 0.5) == (-0.5, 0.5)


def test_forcerange_is_converted_to_ctrl_through_gear(tiny_model):
    # force = gain * gear * ctrl = 1 * 2 * ctrl, and |force| <= 3, so |ctrl| <= 1.5
    lo, hi = control_bounds(tiny_model, act(tiny_model, "force_limited"), 10.0)
    assert lo == pytest.approx(-1.5)
    assert hi == pytest.approx(1.5)


def hinge_id(model):
    return model.joint("hinge").id


def test_target_inside_safe_range_is_accepted(tiny_model):
    safe_lo, safe_hi = validate_target(tiny_model, hinge_id(tiny_model), "hinge", 0.5, 0.05)
    assert (safe_lo, safe_hi) == pytest.approx((-0.95, 0.95))


@pytest.mark.parametrize("target", [1.5, -1.5, 0.98, -0.98])  # outside range, or inside the margin
def test_target_outside_safe_range_is_rejected(tiny_model, target):
    with pytest.raises(JointCommandError):
        validate_target(tiny_model, hinge_id(tiny_model), "hinge", target, 0.05)


@pytest.mark.parametrize("target", [math.nan, math.inf, -math.inf])
def test_non_finite_target_is_rejected(tiny_model, target):
    with pytest.raises(JointCommandError):
        validate_target(tiny_model, hinge_id(tiny_model), "hinge", target, 0.05)

# ----------------------------------------------------------------------------
# 3. Berkeley model: free joint and --freeze-base
# ----------------------------------------------------------------------------

needs_berkeley = pytest.mark.skipif(not os.path.isfile(MODEL_PATH),
                                    reason="Berkeley model not downloaded")


@needs_berkeley
def test_floating_model_has_one_free_joint():
    model = load_model(MODEL_PATH, freeze_base=False)
    assert (model.nq, model.nv) == (29, 28)   # 7 + 22 qpos, 6 + 22 dof


@needs_berkeley
def test_freeze_base_removes_free_joint_and_keeps_arm_mapping():
    floating = load_model(MODEL_PATH, freeze_base=False)
    frozen = load_model(MODEL_PATH, freeze_base=True)
    assert (frozen.nq, frozen.nv) == (22, 22)

    name = "arm_right_shoulder_pitch_joint"
    # Addresses shift by the free joint's 7 qpos / 6 dof ...
    assert frozen.jnt_qposadr[frozen.joint(name).id] == floating.jnt_qposadr[floating.joint(name).id] - 7
    assert frozen.jnt_dofadr[frozen.joint(name).id] == floating.jnt_dofadr[floating.joint(name).id] - 6
    # ... but the joint keeps its range.
    assert list(frozen.jnt_range[frozen.joint(name).id]) == pytest.approx(
        list(floating.jnt_range[floating.joint(name).id]))