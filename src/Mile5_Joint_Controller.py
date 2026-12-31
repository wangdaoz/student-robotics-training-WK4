"""
Milestone 5: single-joint closed-loop position control (the Milestone 3 demo),
running through RobotInterface. No MuJoCo code in the control logic.

Run from the project root:
    python -m src.Mile5_Joint_Controller_version2 --joint arm_right_elbow_joint --target -0.5 --freeze-base
"""

import argparse
import csv
import math
import os
import sys

from src.Mile5_robot_interface import RobotInterface, RobotInterfaceError, RobotStopRequested
from src.Mile5_control_common import (ControlError, bounded_control, check_number, ensure_log_dir,
                                      validate_max_control, validate_target, write_meta)

MODEL_PATH = os.path.normpath(os.path.join(
    os.path.dirname(__file__), "..",
    "models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf",
    "bhl_scene.xml"))

EXIT_OK = 0
EXIT_INVALID_REQUEST = 2
EXIT_INTERRUPTED = 130

def add_arguments(parser):
    """Controller options only. Robot/backend options are added by the run script."""
    parser.add_argument("--joint", default="arm_right_shoulder_pitch_joint", help="Joint to control.")
    parser.add_argument("--target", type=float, default=0.25,
                        help="Target position (rad for hinge, m for slide), inside range minus --margin.")
    parser.add_argument("--Kp", type=float, default=5.0, help="Proportional gain.")
    parser.add_argument("--Kd", type=float, default=0.0,
                        help="Derivative (damping) gain, N*m per rad/s. 0 = pure P control.")
    parser.add_argument("--max-control", "--max_control", dest="max_control", type=float, default=10.0,
                        help="Maximum |torque| command; must fit inside the actuator limits.")
    parser.add_argument("--duration", type=float, default=2.0, help="Simulated seconds, 0 < d <= 30.")
    parser.add_argument("--margin", type=float, default=0.05, help="Safety margin from each joint limit.")
    parser.add_argument("--log-file", default=None,
                        help="CSV log. Default: evidence/logs/mile5_<joint>_t<target>_kp<Kp>.csv")
    parser.add_argument("--list-joints", action="store_true",
                        help="Print every commandable joint with its state and limits, then exit.")
    return parser

class JointController:
    def __init__(self, robot, args):
        self.robot = robot            # a RobotInterface, never the backend or MuJoCo
        self.args = args

    def validate(self):
        """Check the whole request before any motion or logging."""
        a = self.args
        check_number("--margin", a.margin, allow_equal=True)
        check_number("--Kp", a.Kp)
        check_number("--Kd", a.Kd, allow_equal=True)
        check_number("--duration", a.duration)
        if a.duration > 30:
            raise ControlError(f"--duration must be <= 30 s, got {a.duration}.")
        if a.joint not in self.robot.get_joint_names():
            raise ControlError(f"Unknown or non-commandable joint '{a.joint}'.")
        safe_range = validate_target(self.robot, a.joint, a.target, a.margin)
        validate_max_control(self.robot, a.joint, a.max_control)
        return safe_range

    def run(self):
        a = self.args
        safe_lo, safe_hi = self.validate()
        # ---- everything below runs only for a fully validated request ----
        log_file = a.log_file or os.path.join(
            "evidence", "logs", f"mile5_{a.joint}_t{a.target:g}_kp{a.Kp:g}.csv")
        ensure_log_dir(log_file)

        self.robot.reset()
        dt = self.robot.get_timestep()
        n_steps = int(round(a.duration / dt))
        initial_pos = self.robot.get_joint_state(a.joint).position

        # The target is inside the safe range, so inside the margin Kp*error already
        # pushes AWAY from the limit: entering the margin is recorded, not cut.
        margin_warning = None
        if not safe_lo <= initial_pos <= safe_hi:
            margin_warning = f"joint started inside the limit margin (position {initial_pos:.4f})"
        left_margin = margin_warning is None
        stop_reason = None
        saturated_steps = 0
        steps_done = 0

        with open(log_file, "w", newline="") as f:
            writer = csv.writer(f)
            # Each row: state measured at `time` and the control computed from it,
            # which is applied during the following timestep.
            writer.writerow(["time", "joint", "target", "position", "velocity", "error",
                             "raw_control", "applied_control", "saturated"])
            for k in range(n_steps + 1):          # the last pass only logs the final state
                t = self.robot.get_time()
                pos, vel = self.robot.get_joint_state(a.joint)
                if not (math.isfinite(pos) and math.isfinite(vel)):
                    stop_reason = f"non-finite state at t={t:.3f}s (simulation unstable)"
                    break
                if safe_lo <= pos <= safe_hi:
                    left_margin = True
                elif left_margin and margin_warning is None:
                    margin_warning = (f"joint entered the limit margin at t={t:.3f}s "
                                      f"(position {pos:.4f}, safe range [{safe_lo:.4f}, {safe_hi:.4f}])")
                u, u_raw, error = bounded_control(a.target, pos, vel, a.Kp, a.Kd,
                                                  -a.max_control, a.max_control)
                saturated = u != u_raw
                writer.writerow([f"{t:.6f}", a.joint, a.target, pos, vel, error, u_raw, u, int(saturated)])
                if k == n_steps:
                    break
                saturated_steps += saturated
                self.robot.command_joint(a.joint, u)
                self.robot.step()
                steps_done += 1

        final_pos = self.robot.get_joint_state(a.joint).position
        return {
            "argv": sys.argv,
            "joint": a.joint,
            "target": a.target,
            "Kp": a.Kp,
            "Kd": a.Kd,
            "max_control": a.max_control,
            "duration": a.duration,
            "margin": a.margin,
            "freeze_base": a.freeze_base,
            "steps": steps_done,
            "joint_range": list(self.robot.get_joint_limits(a.joint)),
            "initial_position": initial_pos,
            "final_position": final_pos,
            "final_error": a.target - final_pos,
            "saturated_steps": saturated_steps,
            "limit_margin_warning": margin_warning,
            "stop_reason": stop_reason,
            "log_file": os.path.abspath(log_file),
            "robot": self.robot.describe(),
        }

    def stop(self):
        """Stop the robot without letting a stop error hide the original problem."""
        try:
            self.robot.stop()
        except RobotInterfaceError as exc:
            print(f"Warning: {exc}", file=sys.stderr)

def output_summary(s):
    print(f"{s['joint']}: Kp {s['Kp']:g}, Kd {s['Kd']:g}, target {s['target']:+.4f}, "
          f"final {s['final_position']:+.4f} (error {s['final_error']:+.4f}), "
          f"saturated steps {s['saturated_steps']}/{s['steps']}, "
          f"margin warning: {s['limit_margin_warning'] or 'none'}, "
          f"stopped: {s['stop_reason'] or 'no'}. Log: {s['log_file']}")

def print_joint_table(robot):
    for name in robot.get_joint_names():
        state = robot.get_joint_state(name)
        limits = robot.get_joint_limits(name)
        rng = "unlimited" if limits is None else f"[{limits[0]:+.3f}, {limits[1]:+.3f}]"
        print(f"{name:<40} pos {state.position:+.4f}  vel {state.velocity:+.4f}  range {rng}")

def run_with_robot(args, robot):
    """Run the demo on a robot built by the caller. Returns the process exit code.
    Always stops and closes the robot, whatever happens."""
    controller = JointController(robot, args)
    exit_code = EXIT_OK
    try:
        if args.list_joints:
            print_joint_table(robot)
            return EXIT_OK
        summary = controller.run()
        output_summary(summary)
        write_meta(summary, summary["log_file"])
    except ControlError as exc:
        print(f"error: {exc}\nNo motion was started.", file=sys.stderr)
        exit_code = EXIT_INVALID_REQUEST
    except (RobotStopRequested, KeyboardInterrupt) as exc:
        print(f"Interrupted: {exc or 'Ctrl+C'}", file=sys.stderr)
        exit_code = EXIT_INTERRUPTED
    except RobotInterfaceError as exc:
        print(f"Robot error: {exc}", file=sys.stderr)
        exit_code = EXIT_INVALID_REQUEST
    finally:
        controller.stop()
        robot.close()
    return exit_code