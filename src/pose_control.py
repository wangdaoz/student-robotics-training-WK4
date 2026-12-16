"""
Milestone 4: move several joints together through named poses.

Poses and the sequence live in a YAML file. Every pose, joint and target is
validated before the first simulation step. The commanded joints follow one
shared, smoothed timeline; the other actuated joints can be held in place.

Examples:
    python -m src.pose_control --support weld
    python -m src.pose_control --support weld --check-support
    python -m src.pose_control --support none --check-support    # shows why support is needed
"""
from src.position_P_controller import (load_model, build_actuator_index, JointCommandError, resolve_joint, validate_target, control_bounds,
                                       bounded_control, EXIT_OK, EXIT_INVALID_REQUEST)
from src.support_check import SupportMonitor, check_support, has_free_joint
import argparse
import csv
import json
import math
import os
import sys
import time

import mujoco
import yaml

POSES_PATH = os.path.join(os.path.dirname(__file__), "..", "config", "poses.yaml")
MODEL_PATH = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", 
                            "models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf", 
                            "bhl_scene.xml"))
FIXED_SCENE_PATH = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", 
                            "models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf", 
                            "bhl_fixed_base_test.xml"))
EXIT_INTERRUPTED = 130  # EXIT_OK and EXIT_INVALID_REQUEST come from position_P_controller

SUPPORTS = {                      # name: (scene file, remove free joint?)
    "none":   (MODEL_PATH, False),
    "weld":   (FIXED_SCENE_PATH, False),
    "freeze": (MODEL_PATH, True),
}

class StopRun(Exception):
    """Raised inside the loop when the user closes the viewer."""

# --------------------------------------------------------------------------- arguments
def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--poses", default=POSES_PATH,
                        help="YAML file with 'poses', 'sequence', 'move_time' and 'hold_time'.")
    parser.add_argument("--support", choices=SUPPORTS, default="weld",
                        help="How the base is supported: none, weld (scene file) or freeze (code).")
    parser.add_argument("--check-support", action="store_true",
                         help="Run a 3 s zero-control support test, print the result and exit.")
    parser.add_argument("--Kp", type=float, default=20.0, help="P gain for the commanded joints.")
    parser.add_argument("--Kd", type=float, default=1.0, help="D gain for the commanded joints.")
    parser.add_argument("--control", type=float, default=10.0,
                        help="Maximum |torque| (N*m) for the commanded joints.")
    parser.add_argument("--hold-Kp", type=float, default=20.0, help="P gain for held joints.")
    parser.add_argument("--hold-Kd", type=float, default=1.0, help="D gain for held joints.")
    parser.add_argument("--hold-control", type=float, default=10.0,
                        help="Maximum |torque| (N*m) for held joints.")
    parser.add_argument("--no-hold", action="store_true",
                        help="Do not hold the uncommanded joints (they get zero torque).")
    parser.add_argument("--margin", type=float, default=0.05,
                        help="Every pose target must stay this far inside its joint range.")
    parser.add_argument("--log-file", default="evidence/logs/mile4_pose_sequence.csv")
    parser.add_argument("--log-every", type=int, default=5,
                        help="Write one set of rows every N simulation steps.")
    parser.add_argument("--viewer", action="store_true",
                        help="Show the passive MuJoCo viewer and run in real time.")

    return parser.parse_args(argv)
# --------------------------------------------------------------------------- config
def load_pose_config(path):
    if not os.path.isfile(path):
        raise JointCommandError(f"Pose file not found: {path}")
    with open(path) as f:
        config = yaml.safe_load(f)

    if not isinstance(config, dict):
        raise JointCommandError(f"{path}: expected a mapping at the top level.")
    for key in ("poses", "sequence", "move_time", "hold_time"):
        if key not in config:
            raise JointCommandError(f"{path}: missing required key '{key}'.")
    if not isinstance(config["poses"], dict) or not config["poses"]:
        raise JointCommandError(f"{path}: 'poses' must be a non-empty mapping.")
    if not isinstance(config["sequence"], list) or len(config["sequence"]) < 2:
        raise JointCommandError(f"{path}: 'sequence' must list at least two poses.")
    for key in ("move_time", "hold_time"):
        value = config[key]
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
            raise JointCommandError(f"{path}: '{key}' must be a finite number >= 0, got {value!r}.")
    if config["move_time"] == 0:
        raise JointCommandError(f"{path}: 'move_time' must be > 0 (a jump would be a torque spike).")
    return config

def check_pose_structure(config):
    errors = []
    poses = config.get('poses', {})
    sequence = config.get('sequence', [])

    if not sequence:
        return ["The sequence of poses is empty!"]

    # Check 1: every pose in the sequence is defined in the poses dictionary
    for pose_name in sequence:
        if pose_name not in poses:
            errors.append(f"sequence uses unknown pose '{pose_name}'; defined: {list(poses)}")

    for pose_name, pose in poses.items():
        if not isinstance(pose, dict) or not pose:
            errors.append(f"pose '{pose_name}' must be a non-empty mapping of joint: target")
    if errors:
        return errors     # can't compare poses that don't exist

    # Check 2: every pose lists the same joints as the first one
    ref_name = sequence[0]
    ref_joints = set(poses[ref_name].keys())  # set of the joint names (dict keys)

    for pose_name in poses:
        joints = set(poses[pose_name].keys())
        missing = ref_joints - joints
        extra = joints - ref_joints
        if missing:
            errors.append(f"pose '{pose_name}' is missing {sorted(missing)} (compared with '{ref_name}')")
        if extra:
            errors.append(f"pose '{pose_name}' has extra {sorted(extra)} (compared with '{ref_name}')")

    return errors

def validate_gains(args):
    for name in ("Kp", "hold_Kp", "control", "hold_control"):
        value = getattr(args, name)
        if not math.isfinite(value) or value <= 0:
            raise JointCommandError(f"--{name.replace('_', '-')} must be positive and finite, got {value}.")
    for name in ("Kd", "hold_Kd", "margin"):
        value = getattr(args, name)
        if not math.isfinite(value) or value < 0:
            raise JointCommandError(f"--{name.replace('_', '-')} must be >= 0 and finite, got {value}.")
    if args.log_every < 1:
        raise JointCommandError(f"--log-every must be >= 1, got {args.log_every}.")

# ----- hold the joints do not commond
def choose_held_joints(actuated_joints, commanded_joints):
    return [joint for joint in actuated_joints if joint not in commanded_joints]

def record_hold_targets(data, held):
    return {joint: float(data.joint(joint).qpos[0]) for joint in held}

def find_actuated_joints(model):
    """Return {joint name: actuator id} for every joint driven by an actuator,
    in the model's joint order."""
    joint_to_act = {}
    for joint_id in sorted(build_actuator_index(model)):
        name = model.joint(int(joint_id)).name
        _, act_id = resolve_joint(model, name)   # raises if not exactly one plain motor
        joint_to_act[name] = act_id
    return joint_to_act

def validate_poses(model, config, joint_to_act, margin):
    """Check everything about the poses. Collect all problems, then raise once."""
    errors = check_pose_structure(config)
    if errors:
        raise JointCommandError("invalid pose file:\n  " + "\n  ".join(errors))

    for pose_name, pose in config["poses"].items():
        for joint, target in pose.items():
            if joint not in joint_to_act:
                errors.append(f"pose '{pose_name}': '{joint}' is not an actuated joint")
                continue
            if isinstance(target, bool) or not isinstance(target, (int, float)):
                errors.append(f"pose '{pose_name}': target for '{joint}' is not a number ({target!r})")
                continue
            try:
                validate_target(model, model.joint(joint).id, joint, float(target), margin)
            except JointCommandError as exc:
                errors.append(f"pose '{pose_name}': {exc}")
    if errors:
        raise JointCommandError("invalid pose targets:\n  " + "\n  ".join(errors))

# --------------------------------------------------------------------------- timeline

def smoothstep(s):
    """0 -> 1 with zero slope at both ends, so targets start and stop gently."""
    return 3 * s * s - 2 * s * s * s


def build_segments(config, start):
    """First move from the measured start to the first pose, then pose to pose.
    Each segment starts from the previous segment's goal (the commanded target),
    so the target never jumps."""
    poses, sequence = config["poses"], config["sequence"]
    segments = []
    previous_goal, previous_name = start, "start"
    for name in sequence:
        goal = {j: float(v) for j, v in poses[name].items()}
        segments.append({"move": f"move:{previous_name}->{name}", "hold": f"hold:{name}",
                         "start": previous_goal, "goal": goal})
        previous_goal, previous_name = goal, name
    return segments
    
def run_sequence(argvs, hold_others=True):
    # ---- 1. validate everything before any simulation step
    validate_gains(argvs)
    config = load_pose_config(argvs.poses)
    scene, freeze = SUPPORTS[argvs.support]
    model = load_model(scene, freeze)
    joint_to_act = find_actuated_joints(model)

    expect_free = argvs.support != "freeze"
    if has_free_joint(model) != expect_free:
        raise JointCommandError(f"support '{argvs.support}': free joint present = "
                                f"{has_free_joint(model)}, expected {expect_free} ({scene})")
    print(f"support: {argvs.support}  nq={model.nq} nv={model.nv}")

    validate_poses(model, config, joint_to_act, argvs.margin)

    commanded = list(config["poses"][config["sequence"][0]])  # keeps the YAML order
    held = choose_held_joints(list(joint_to_act), set(commanded)) if hold_others else []

    # ---- 2. ONE MjData for everything. mj_forward computes the base pose
    #         (xpos/xquat) before the support monitor reads it.
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)
    if argvs.check_support:
        report = check_support(model, data)
        print(json.dumps(report, indent=2))
        return "report", report
    monitor = SupportMonitor(model, data)    # watches the same data the loop steps

    print(f"{len(joint_to_act)} actuated joints: commanding {len(commanded)}, holding {len(held)}")

    # ---- 2. set up the simulation and per-joint settings
    qadr = {j: model.jnt_qposadr[model.joint(j).id] for j in joint_to_act}
    vadr = {j: model.jnt_dofadr[model.joint(j).id] for j in joint_to_act}
    act = joint_to_act

    gains = {j: (argvs.Kp, argvs.Kd) for j in commanded}
    gains.update({j: (argvs.hold_Kp, argvs.hold_Kd) for j in held})
    bounds = {j: control_bounds(model, act[j], argvs.control) for j in commanded}
    bounds.update({j: control_bounds(model, act[j], argvs.hold_control) for j in held})

    start = {j: float(data.qpos[qadr[j]]) for j in commanded}
    hold_target = record_hold_targets(data, held)
    segments = build_segments(config, start)

    dt = model.opt.timestep
    n_move = max(1, round(config["move_time"] / dt))
    n_hold = round(config["hold_time"] / dt)

    # ---- 3. statistics for the summary
    max_error = {j: 0.0 for j in commanded}
    saturated_steps = {j: 0 for j in commanded}
    hold_end_error = {}  # pose name -> {joint: error at the end of its hold}
    held_max_dev = {j: 0.0 for j in held}

    status = "completed"
    step = 0
    os.makedirs(os.path.dirname(os.path.abspath(argvs.log_file)), exist_ok=True)

    viewer = None
    if argvs.viewer:
        from mujoco import viewer as mj_viewer  # imported only when needed
        viewer = mj_viewer.launch_passive(model, data)
    wall_start = time.perf_counter()

    with open(argvs.log_file, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time", "phase", "joint", "target", "position", "velocity",
                         "error", "control", "control_raw", "saturated"])

        def control_step(targets, phase):
            nonlocal step
            log_now = step % argvs.log_every == 0
            # read all states, compute all controls, write all controls
            for j, target in targets.items():
                q, dq = float(data.qpos[qadr[j]]), float(data.qvel[vadr[j]])
                u, u_raw, error = bounded_control(target, q, dq, *gains[j], *bounds[j])
                data.ctrl[act[j]] = u
                max_error[j] = max(max_error[j], abs(error))
                saturated = u != u_raw
                saturated_steps[j] += saturated
                if log_now:
                    writer.writerow([f"{data.time:.4f}", phase, j, f"{target:.6f}", f"{q:.6f}",
                                     f"{dq:.6f}", f"{error:.6f}", f"{u:.6f}", f"{u_raw:.6f}",
                                     int(saturated)])
            for j in held:
                q, dq = float(data.qpos[qadr[j]]), float(data.qvel[vadr[j]])
                u, _, _ = bounded_control(hold_target[j], q, dq, *gains[j], *bounds[j])
                data.ctrl[act[j]] = u
                held_max_dev[j] = max(held_max_dev[j], abs(q - hold_target[j]))

            mujoco.mj_step(model, data)  # ONE step for all joints
            monitor.update()
            step += 1

            if viewer is not None:
                if not viewer.is_running():
                    raise StopRun("viewer closed")
                viewer.sync()
                lag = data.time - (time.perf_counter() - wall_start)
                if lag > 0:
                    time.sleep(lag)

        try:
            for i, seg in enumerate(segments, start=1):
                for k in range(n_move):
                    s = smoothstep((k + 1) / n_move)
                    targets = {j: seg["start"][j] + s * (seg["goal"][j] - seg["start"][j])
                               for j in commanded}
                    control_step(targets, seg["move"])
                for _ in range(n_hold):
                    control_step(seg["goal"], seg["hold"])
                hold_end_error[f"{i}. {seg['hold']}"] = {  # numbered: a pose can repeat
                    j: seg["goal"][j] - float(data.qpos[qadr[j]]) for j in commanded}
        except KeyboardInterrupt:
            status = "interrupted (Ctrl+C)"
        except StopRun as exc:
            status = f"interrupted ({exc})"
        finally:
            data.ctrl[:] = 0.0  # stop commanding: the robot goes limp, nothing keeps pushing
            if viewer is not None:
                viewer.close()

    # ---- 4. summary and metadata
    summary = {
        "status": status,
        "argv": sys.argv,
        "pose_file": os.path.abspath(argvs.poses),
        "sequence": config["sequence"],
        "move_time": config["move_time"],
        "hold_time": config["hold_time"],
        "support_mode": argvs.support,
        "scene": os.path.abspath(scene),
        "free_joint_removed": freeze,
        "nq": model.nq,
        "nv": model.nv,
        "mujoco_version": mujoco.__version__,
        "timestep": dt,
        "steps": step,
        "commanded": commanded,
        "gains": {"Kp": argvs.Kp, "Kd": argvs.Kd, "control": argvs.control},
        "held": held,
        "hold_gains": {"Kp": argvs.hold_Kp, "Kd": argvs.hold_Kd, "control": argvs.hold_control},
        "max_abs_error": max_error,
        "saturated_fraction": {j: saturated_steps[j] / max(step, 1) for j in commanded},
        "hold_end_error": hold_end_error,
        "held_max_deviation": held_max_dev,
        "log_file": os.path.abspath(argvs.log_file),
        "support": monitor.report(),
    }
    with open(argvs.log_file + ".meta.json", "w") as f:
        json.dump(summary, f, indent=2)
    return "Summary", summary


# --------------------------------------------------------------------------- main

def print_summary(summary):
    print(f"\nstatus: {summary['status']}  ({summary['steps']} steps)")
    joints = summary["commanded"]
    width = max(len(j) for j in joints)
    print(f"{'joint':<{width}}  max|err|  saturated")
    for j in joints:
        print(f"{j:<{width}}  {summary['max_abs_error'][j]:8.4f}  "
              f"{100 * summary['saturated_fraction'][j]:8.1f}%")
    print("\nerror at the end of each hold (rad):")
    for phase, errors in summary["hold_end_error"].items():
        values = "  ".join(f"{errors[j]:+.4f}" for j in joints)
        print(f"  {phase:<19} {values}")
    if summary["held"]:
        worst = max(summary["held_max_deviation"], key=summary["held_max_deviation"].get)
        print(f"\nheld joints: largest deviation {summary['held_max_deviation'][worst]:.4f} rad ({worst})")
    print(f"\nlog: {summary['log_file']}")
    sup = summary["support"]
    print(f"support ({summary['support_mode']}): base drift {sup['max_base_drift_mm']} mm, "
          f"tilt {sup['max_base_tilt_deg']} deg, floor contact in "
          f"{sup['floor_contact_steps']}/{sup['steps']} steps {sup['floor_contact_bodies']}")

def main(argv=None):
    args = parse_args(argv)
    try:
        result_flag, result = run_sequence(args, hold_others=not args.no_hold)
    except JointCommandError as exc:
        print(f"error: {exc}", file=sys.stderr)
        print("No motion was started.", file=sys.stderr)
        return EXIT_INVALID_REQUEST
    if result_flag == "report":
        return EXIT_OK
    
    summary = result
    print_summary(summary)
    return EXIT_OK if summary["status"] == "completed" else EXIT_INTERRUPTED


if __name__ == "__main__":
    sys.exit(main())