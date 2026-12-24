from src.Mile5_robot_interface_version1 import RobotInterface as robot_interface
from src.Mile5_robot_interface_version1 import RobotInterfaceError
import argparse
import csv
import json
import math
import os
import time
import sys

MODEL_PATH = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", 
                            "models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf", 
                            "bhl_scene.xml"))
EXIT_OK = 0
EXIT_INVALID_REQUEST = 2

class JointCommandError(Exception):
    """An invalid request: rejected before any simulation or logging happens."""

def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument(
        "--joint", type = str, default = "arm_right_shoulder_pitch_joint",
        help = "the target joint to control"
               "the default target joint is arm_right_shoulder_pitch_joint."
    )
    parser.add_argument(
        "--target", type = float, default = 0.25,
        help = "Target joint position (rad for hinge, m for slide). "
                "Must lie inside the joint range minus --margin."
    )
    parser.add_argument(
        "--Kp", type=float, default=5.0,
        help="The proportional gain for the position controller."
    )
    parser.add_argument(
        "--Kd", type=float, default=0.0,
        help="Derivative (damping) gain, N*m per rad/s. 0 (default) = pure P control."
    )
    parser.add_argument(
        "--max_control", type=float, default=10.0,
        help="maximum torque magnitude"
             "[-max_control, +max_control] (N*m for this model's motors). "
             "Validated against ctrlrange (if limited) and forcerange via gear (if limited)."
    )
    parser.add_argument(
        "--duration", type=float, default=2.0,
        help="Simulated duration in seconds (finite, 0 < d <= 30).",
    )
    parser.add_argument("--margin", type=float, default=0.05,
                        help="Safety margin from each joint limit. Targets inside the margin "
                             "if the joint enters the margin during the run it is recorded as a warning "
                             "(the command is not cut, because P control already pushes away from the limit)."
    )
    parser.add_argument(
        "--freeze-base", action="store_true",
        help="Weld the floating base to the world so only the selected "
             "joint moves, isolating the measurement from the robot "
             "free-falling under gravity. Documented, code-only change -- "
             "does not modify the official MJCF file on disk.",
    )
    parser.add_argument("--model", default=MODEL_PATH, help="Path to the MJCF scene.")
    parser.add_argument(
        "--log-file", type=str, default=None,
        help="Where to write the before/after numerical evidence(CSV)."
             "Default: evidence/logs/mile5_<joint>_t<target>_kp<Kp>.csv, "
             "so runs with different gains do not overwrite each other.",
    )

    return parser.parse_args(argv)

class JointController:
    def __init__(self, arguements = None):
        self.argvs = arguements
        self.robot = robot_interface(None, arguements, None)

    def command_joint(self):
        ExitCode, summary = self.robot.command_joint()
        if summary:
            output_summary(summary)
            with open(self.argvs.log_file + ".meta.json", "w") as f:
                json.dump(summary, f, indent=2)

        return ExitCode, summary

    def stop_joint(self):
        self.robot.stop_a_joint()

    def get_joint_names(self):
        try:
            ExitCode, joint_names = self.robot.get_joint_names()
            return ExitCode, joint_names

        except RobotInterfaceError as exc:
            return EXIT_INVALID_REQUEST, None

    def get_joint_state(self):
            ExitCode, joint_state = self.robot.get_joint_state()
            return ExitCode, joint_state

    def get_joint_limits(self):
            ExitCode, joint_range_str = self.robot.get_joint_limits()
            return ExitCode, joint_range_str

def output_summary(summary):
    print(f"{summary['joint']}: Kp {summary['Kp']:g}, target {summary['target']:+.4f}, "
        f"final {summary['final_position']:+.4f} (error {summary['final_error']:+.4f}), "
        f"saturated steps {summary['saturated_steps']}/{summary['steps'] + 1}, "
        f"margin warning: {summary['limit_margin_warning'] or 'none'}, "
        f"stopped: {summary['stop_reason'] or 'no'}. Log: {summary['log_file']}")

def main(argv=None):
    args = parse_args(argv)
    joint_controller = JointController(args)
    # ExitCode, summary = joint_controller.command_joint()
    #joint_controller.stop_joint
    #ExitCode, joint_names = joint_controller.get_joint_names()
    # ExitCode, joint_state = joint_controller.get_joint_state()
    ExitCode, joint_range_str = joint_controller.get_joint_limits()
    return ExitCode

if __name__ == "__main__":
    sys.exit(main())