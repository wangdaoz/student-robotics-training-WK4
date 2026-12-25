from src.Mile5_robot_interface_version1 import RobotInterface as robot_interface
from src.Mile5_robot_interface_version1 import RobotInterfaceError

import argparse
import csv
import json
import math
import os
import sys
import time

import yaml

POSES_PATH = os.path.join(os.path.dirname(__file__), "..", "config", "poses.yaml")
MODEL_PATH = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", 
                            "models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf", 
                            "bhl_scene.xml"))
FIXED_SCENE_PATH = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", 
                            "models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf", 
                            "bhl_fixed_base_test.xml"))
EXIT_INTERRUPTED = 130
EXIT_INVALID_REQUEST = 2  

SUPPORTS = {                      # name: (scene file, remove free joint?)
    "none":   (MODEL_PATH, False),
    "weld":   (FIXED_SCENE_PATH, False),
    "freeze": (MODEL_PATH, True),
}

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
    parser.add_argument("--log-file", default="evidence/logs/mile5_pose_sequence.csv")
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

class PoseController:
    def __init__(self, config , robot_interface, arguements):
        self.robot = robot_interface(arguements, None, config)           # a RobotInterface, never the backend or MuJoCo
        self.argvs = arguements
        self.log = []

    def reset(self):
        """Reset the robot AND the controller's own state."""
        self.robot.reset()            # interface -> backend.reset_simulation() -> MuJoCo
        self.log.clear()              # controller-owned state is reset here, not in the backend

    def stop(self):
        self.robot.stop()
        
    def run(self):
        ExitCode, result_flag, result_msg = None, None, None
        try:
            self.reset()             # start every run from a known state
            ExitCode, result_flag, result_msg = self.robot.running_pose_sequence()
            with open(self.argvs.log_file + ".meta.json", "w") as f:
                json.dump(result_msg, f, indent=2)
            if result_flag == "report":
                print_support_report(result_msg)
            else:
                print_summary(result_msg)
         
        except RobotInterfaceError as e:
            print(f"Robot error: {e}")
        except KeyboardInterrupt:
            print("Interrupted by user")
        finally:
            self.robot.stop()         # clean termination either way
        return ExitCode, result_flag, result_msg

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

def main(argv=None):
    args = parse_args(argv)
    config = load_pose_config(args.poses)
    pose_controller = PoseController(config, robot_interface, args)
    """
    ExitCode, result_flag, result_msg = pose_controller.run()
    with open(args.log_file + ".meta.json", "w") as f:
        json.dump(result_msg, f, indent=2)
    if result_flag == "report":
        print_support_report(result_msg)
    elif result_flag == "summary":
        print_summary(result_msg)
    pose_controller.stop()
    pose_controller.reset()
    """
    # ExitCode, joint_names = pose_controller.get_joint_names()
    # ExitCode, joint_state = pose_controller.get_joint_state()
    ExitCode, joint_state = pose_controller.get_joint_limits()
    return ExitCode

if __name__ == "__main__":
    sys.exit(main())