"""
Milestone 5: controller helpers shared by the joint and pose controllers.
Robot-independent: everything goes through a RobotInterface.
"""


import json
import math
import os


class ControlError(Exception):
    """An invalid controller request: rejected before any motion or logging."""

def bounded_control(target, position, velocity, Kp, Kd, u_lo, u_hi):
    """P (Kd = 0) or PD control, clipped to [u_lo, u_hi].
    Returns the clipped control, the raw control and the error, so
    saturation shows in the log instead of being hidden."""
    error = target - position
    u_raw = Kp * error - Kd * velocity
    u = min(max(u_raw, u_lo), u_hi)
    return u, u_raw, error

def smoothstep(s):
    """0 -> 1 with zero slope at both ends, so targets start and stop gently."""
    return 3 * s * s - 2 * s * s * s

def check_number(name, value, minimum=0.0, allow_equal=False):
    ok = math.isfinite(value) and (value >= minimum if allow_equal else value > minimum)
    if not ok:
        sign = ">=" if allow_equal else ">"
        raise ControlError(f"{name} must be finite and {sign} {minimum}, got {value}.")

def validate_target(robot, joint, target, margin):
    """Target must be finite and at least `margin` inside the joint range.
    Returns the safe range (lo + margin, hi - margin)."""
    if isinstance(target, bool) or not isinstance(target, (int, float)) or not math.isfinite(target):
        raise ControlError(f"Target for '{joint}' must be a finite number, got {target!r}.")
    limits = robot.get_joint_limits(joint)
    if limits is None:
        raise ControlError(f"Joint '{joint}' has no range; refusing to command it.")
    lo, hi = limits
    safe_lo, safe_hi = lo + margin, hi - margin
    if not safe_lo <= target <= safe_hi:
        raise ControlError(
            f"Target {target} is outside the safe range of '{joint}': "
            f"[{safe_lo:.4f}, {safe_hi:.4f}] (joint range [{lo:.4f}, {hi:.4f}], margin {margin}).")
    return safe_lo, safe_hi

def validate_max_control(robot, joint, max_control):
    """The controller may output anything in [-max_control, +max_control],
    so both ends must be commands the actuator accepts."""
    check_number("max_control", max_control)
    lo, hi = robot.get_command_limits(joint)
    if not (lo <= -max_control and max_control <= hi):
        raise ControlError(f"max_control {max_control} allows commands outside the "
                           f"actuator limits [{lo}, {hi}] of '{joint}'.")

def write_meta(summary, log_file):
    path = log_file + ".meta.json"
    with open(path, "w") as f:
        json.dump(summary, f, indent=2)
    return path

def ensure_log_dir(log_file):
    os.makedirs(os.path.dirname(os.path.abspath(log_file)), exist_ok=True)