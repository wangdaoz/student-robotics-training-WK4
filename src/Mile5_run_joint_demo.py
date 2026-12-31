"""
Milestone 5: run script for the single-joint demo (Milestone 3).

Composition root: the ONLY place, apart from the backend itself, that knows the
robot is a MuJoCo simulation. It builds MujocoBackend, wraps it in
RobotInterface and hands the interface to the joint controller.
Swapping in a future hardware backend means changing only this file.

Run from the project root:
    python -m src.Mile5_run_joint_demo --joint arm_right_elbow_joint --target -0.5 --freeze-base
"""

import argparse
import os
import sys

from src.Mile5_MuJoCo_Backend import MujocoBackend
from src.Mile5_robot_interface import RobotInterface
import src.Mile5_Joint_Controller as joint_controller

MODEL_PATH = os.path.normpath(os.path.join(
    os.path.dirname(__file__), "..",
    "models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf",
    "bhl_scene.xml"))


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    joint_controller.add_arguments(parser)               # controller options
    robot = parser.add_argument_group("robot (MuJoCo backend) options")
    robot.add_argument("--model", default=MODEL_PATH, help="Path to the MJCF scene.")
    robot.add_argument("--freeze-base", action="store_true",
                       help="Weld the floating base to the world in code (MJCF on disk unchanged).")
    robot.add_argument("--viewer", action="store_true", help="Show the MuJoCo viewer in real time.")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    try:
        robot = RobotInterface(MujocoBackend(args.model, freeze_base=args.freeze_base, viewer=args.viewer))
    except Exception as exc:
        print(f"error: could not start the robot: {exc}", file=sys.stderr)
        return joint_controller.EXIT_INVALID_REQUEST
    return joint_controller.run_with_robot(args, robot)


if __name__ == "__main__":
    sys.exit(main())