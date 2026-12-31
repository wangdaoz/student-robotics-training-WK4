"""
Milestone 5: multi-joint pose sequence (the Milestone 4 demo), running through
RobotInterface. No MuJoCo code in the pose/control logic.

Run from the project root:
    python -m src.Mile5_Pose_Controller --support weld
    python -m src.Mile5_Pose_Controlller --support freeze --check-support
"""

import argparse
import csv
import math
import os
import sys

import yaml

from src.Mile5_robot_interface import RobotInterface, RobotInterfaceError, RobotStopRequested
from src.Mile5_control_common import (ControlError, bounded_control, check_number, ensure_log_dir,
                                      smoothstep, validate_target, write_meta)

POSES_PATH = os.path.join(os.path.dirname(__file__), "..", "config", "poses.yaml")
MJCF_DIR = os.path.normpath(os.path.join(
    os.path.dirname(__file__), "..",
    "models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf"))
MODEL_PATH = os.path.join(MJCF_DIR, "bhl_scene.xml")
FIXED_SCENE_PATH = os.path.join(MJCF_DIR, "bhl_fixed_base_test.xml")

SUPPORT_MODES = ("none", "weld", "freeze")
EXIT_OK = 0
EXIT_INVALID_REQUEST = 2
EXIT_INTERRUPTED = 130

# --------------------------------------------------------------------------- arguments
def add_arguments(parser):
    """Controller options only. Robot/backend options are added by the run script."""
    parser.add_argument("--poses", default=POSES_PATH,
                        help="YAML file with 'poses', 'sequence', 'move_time' and 'hold_time'.")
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
    parser.add_argument("--log-file", default="evidence/logs/mile5_pose_sequence.csv")
    parser.add_argument("--log-every", type=int, default=5,
                        help="Write one set of rows every N simulation steps.")
    return parser

# --------------------------------------------------------------------------- config
def load_pose_config(path):
    if not os.path.isfile(path):
        raise ControlError(f"Pose file not found: {path}")
    with open(path) as f:
        try:
            config = yaml.safe_load(f)
        except yaml.YAMLError as exc:
            raise ControlError(f"{path}: not valid YAML: {exc}") from exc
    if not isinstance(config, dict):
        raise ControlError(f"{path}: expected a mapping at the top level.")
    for key in ("poses", "sequence", "move_time", "hold_time"):
        if key not in config:
            raise ControlError(f"{path}: missing required key '{key}'.")
    if not isinstance(config["poses"], dict) or not config["poses"]:
        raise ControlError(f"{path}: 'poses' must be a non-empty mapping.")
    if not isinstance(config["sequence"], list) or len(config["sequence"]) < 2:
        raise ControlError(f"{path}: 'sequence' must list at least two poses.")
    for key in ("move_time", "hold_time"):
        value = config[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) \
                or not math.isfinite(value) or value < 0:
            raise ControlError(f"{path}: '{key}' must be a finite number >= 0, got {value!r}.")
    if config["move_time"] == 0:
        raise ControlError(f"{path}: 'move_time' must be > 0 (a jump would be a torque spike).")
    return config

def check_pose_structure(config):
    errors = []
    poses, sequence = config["poses"], config["sequence"]
    for name in sequence:
        if name not in poses:
            errors.append(f"sequence uses unknown pose '{name}'; defined: {list(poses)}")
    for name, pose in poses.items():
        if not isinstance(pose, dict) or not pose:
            errors.append(f"pose '{name}' must be a non-empty mapping of joint: target")
    if errors:
        return errors
    ref_name = sequence[0]
    ref_joints = set(poses[ref_name])
    for name, pose in poses.items():
        missing, extra = ref_joints - set(pose), set(pose) - ref_joints
        if missing:
            errors.append(f"pose '{name}' is missing {sorted(missing)} (compared with '{ref_name}')")
        if extra:
            errors.append(f"pose '{name}' has extra {sorted(extra)} (compared with '{ref_name}')")
    return errors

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

def validate_poses(robot, config, margin):
    """Check every pose against the robot. Collect all problems, then raise once."""
    errors = check_pose_structure(config)
    if errors:
        raise ControlError("invalid pose file:\n  " + "\n  ".join(errors))
    known = set(robot.get_joint_names())
    for pose_name, pose in config["poses"].items():
        for joint, target in pose.items():
            if joint not in known:
                errors.append(f"pose '{pose_name}': '{joint}' is not a commandable joint")
                continue
            try:
                validate_target(robot, joint, target, margin)
            except ControlError as exc:
                errors.append(f"pose '{pose_name}': {exc}")
    if errors:
        raise ControlError("invalid pose targets:\n  " + "\n  ".join(errors))


def validate_gains(args):
    for name in ("Kp", "hold_Kp", "control", "hold_control"):
        check_number(f"--{name.replace('_', '-')}", getattr(args, name))
    for name in ("Kd", "hold_Kd", "margin"):
        check_number(f"--{name.replace('_', '-')}", getattr(args, name), allow_equal=True)
    if args.log_every < 1:
        raise ControlError(f"--log-every must be >= 1, got {args.log_every}.")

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

def command_bounds(robot, joint, max_control):
    """[-max_control, +max_control] narrowed to what the actuator accepts."""
    lo, hi = robot.get_command_limits(joint)
    return max(-max_control, lo), min(max_control, hi)

# --------------------------------------------------------------------------- controller
class PoseController:
    def __init__(self, robot, config, args):
        self.robot = robot            # a RobotInterface, never the backend or MuJoCo
        self.config = config
        self.args = args

    def validate(self):
        validate_gains(self.args)
        validate_poses(self.robot, self.config, self.args.margin)

    def check_support(self, seconds=3.0):
        """Zero torque on every joint for a few seconds, before any motion."""
        self.robot.reset()
        for joint in self.robot.get_joint_names():
            self.robot.command_joint(joint, 0.0)
        self.robot.step(max(1, round(seconds / self.robot.get_timestep())))
        report = self.robot.support_report()
        self.robot.reset()            # leave the robot at its start
        return report

    def run(self):
        """Returns ("report", support_report) or ("summary", summary)."""
        a, cfg, robot = self.args, self.config, self.robot
        self.validate()               # ---- 1. everything checked before any step
        if a.check_support:
            return "report", self.check_support()

        commanded = list(cfg["poses"][cfg["sequence"][0]])        # keeps the YAML order
        held = [] if a.no_hold else [j for j in robot.get_joint_names() if j not in commanded]
        print(f"{len(robot.get_joint_names())} actuated joints: "
              f"commanding {len(commanded)}, holding {len(held)}")

        gains = {j: (a.Kp, a.Kd) for j in commanded}
        gains.update({j: (a.hold_Kp, a.hold_Kd) for j in held})
        bounds = {j: command_bounds(robot, j, a.control) for j in commanded}
        bounds.update({j: command_bounds(robot, j, a.hold_control) for j in held})

        # ---- 2. start from a known state
        robot.reset()
        start = {j: robot.get_joint_state(j).position for j in commanded}
        hold_target = {j: robot.get_joint_state(j).position for j in held}
        segments = build_segments(cfg, start)
        dt = robot.get_timestep()
        n_move = max(1, round(cfg["move_time"] / dt))
        n_hold = round(cfg["hold_time"] / dt)

        # ---- 3. statistics for the summary
        max_error = {j: 0.0 for j in commanded}
        saturated_steps = {j: 0 for j in commanded}
        hold_end_error = {}
        held_max_dev = {j: 0.0 for j in held}
        status, step = "completed", 0
        ensure_log_dir(a.log_file)

        with open(a.log_file, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["time", "phase", "joint", "target", "position", "velocity",
                             "error", "control", "control_raw", "saturated"])

            def control_step(targets, phase):
                nonlocal step
                log_now = step % a.log_every == 0
                t = robot.get_time()
                # read all states, compute all controls, send all commands, then ONE step
                for j, target in targets.items():
                    q, dq = robot.get_joint_state(j)
                    u, u_raw, error = bounded_control(target, q, dq, *gains[j], *bounds[j])
                    robot.command_joint(j, u)
                    max_error[j] = max(max_error[j], abs(error))
                    saturated = u != u_raw
                    saturated_steps[j] += saturated
                    if log_now:
                        writer.writerow([f"{t:.4f}", phase, j, f"{target:.6f}", f"{q:.6f}",
                                         f"{dq:.6f}", f"{error:.6f}", f"{u:.6f}", f"{u_raw:.6f}",
                                         int(saturated)])
                for j in held:
                    q, dq = robot.get_joint_state(j)
                    u, _, _ = bounded_control(hold_target[j], q, dq, *gains[j], *bounds[j])
                    robot.command_joint(j, u)
                    held_max_dev[j] = max(held_max_dev[j], abs(q - hold_target[j]))
                robot.step()
                step += 1

            try:
                for i, seg in enumerate(segments, start=1):
                    for k in range(n_move):
                        s = smoothstep((k + 1) / n_move)
                        targets = {j: seg["start"][j] + s * (seg["goal"][j] - seg["start"][j])
                                   for j in commanded}
                        control_step(targets, seg["move"])
                    for _ in range(n_hold):
                        control_step(seg["goal"], seg["hold"])
                    hold_end_error[f"{i}. {seg['hold']}"] = {   # numbered: a pose can repeat
                        j: seg["goal"][j] - robot.get_joint_state(j).position for j in commanded}
            except KeyboardInterrupt:
                status = "interrupted (Ctrl+C)"
            except RobotStopRequested as exc:
                status = f"interrupted ({exc})"
            finally:
                self.stop()           # robot-level stop replaces data.ctrl[:] = 0

        summary = {
            "status": status,
            "argv": sys.argv,
            "pose_file": os.path.abspath(a.poses),
            "sequence": cfg["sequence"],
            "move_time": cfg["move_time"],
            "hold_time": cfg["hold_time"],
            "support_mode": a.support,
            "steps": step,
            "commanded": commanded,
            "gains": {"Kp": a.Kp, "Kd": a.Kd, "control": a.control},
            "held": held,
            "hold_gains": {"Kp": a.hold_Kp, "Kd": a.hold_Kd, "control": a.hold_control},
            "max_abs_error": max_error,
            "saturated_fraction": {j: saturated_steps[j] / max(step, 1) for j in commanded},
            "hold_end_error": hold_end_error,
            "held_max_deviation": held_max_dev,
            "log_file": os.path.abspath(a.log_file),
            "support": robot.support_report(),
            "robot": robot.describe(),
        }
        return "summary", summary

    def stop(self):
        """Stop the robot without letting a stop error hide the original problem."""
        try:
            self.robot.stop()
        except RobotInterfaceError as exc:
            print(f"Warning: {exc}", file=sys.stderr)

# --------------------------------------------------------------------------- output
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


def print_support_report(report):
    print(f"\nSupport report for {report['root_body']}:")
    print(f"  max base drift: {report['max_base_drift_mm']} mm")
    print(f"  max base tilt: {report['max_base_tilt_deg']} deg")
    print(f"  floor contact in {report['floor_contact_steps']}/{report['steps']} steps")
    if report["floor_contact_bodies"]:
        print(f"  floor contact bodies: {report['floor_contact_bodies']}")
    print(f"  final base height: {report['final_base_height_m']} m")

# --------------------------------------------------------------------------- entry point
def run_with_robot(args, config, robot):
    """Run the demo on a robot built by the caller. Returns the process exit code.
    Always stops and closes the robot, whatever happens."""
    controller = PoseController(robot, config, args)
    try:
        kind, result = controller.run()
        if kind == "report":
            print_support_report(result)
            return EXIT_OK
        print_summary(result)
        write_meta(result, args.log_file)
        return EXIT_OK if result["status"] == "completed" else EXIT_INTERRUPTED
    except ControlError as exc:
        print(f"error: {exc}\nNo motion was started.", file=sys.stderr)
        return EXIT_INVALID_REQUEST
    except RobotInterfaceError as exc:
        print(f"Robot error: {exc}", file=sys.stderr)
        return EXIT_INVALID_REQUEST
    finally:
        controller.stop()
        robot.close()