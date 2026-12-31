"""
Milestone 5: run script for the pose-sequence demo (Milestone 4).

Composition root: the ONLY place, apart from the backend itself, that knows the
robot is a MuJoCo simulation. It picks the scene for the support mode, builds
MujocoBackend, wraps it in RobotInterface and hands the interface to the pose
controller. Swapping in a future hardware backend means changing only this file.

Run from the project root:
    python -m src.Mile5_run_pose_demo --support weld
    python -m src.Mile5_run_pose_demo --support freeze --check-support
"""

import argparse
import os
import sys

from src.Mile5_MuJoCo_Backend import MujocoBackend
from src.Mile5_robot_interface import RobotInterface
import src.Mile5_Pose_controller as pose_controller

MJCF_DIR = os.path.normpath(os.path.join(
    os.path.dirname(__file__), "..",
    "models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf"))
MODEL_PATH = os.path.join(MJCF_DIR, "bhl_scene.xml")
FIXED_SCENE_PATH = os.path.join(MJCF_DIR, "bhl_fixed_base_test.xml")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    pose_controller.add_arguments(parser)                # controller options
    robot = parser.add_argument_group("robot (MuJoCo backend) options")
    robot.add_argument("--support", choices=("none", "weld", "freeze"), default="weld",
                       help="How the base is supported: none, weld (scene file) or freeze (code).")
    robot.add_argument("--scene", default=MODEL_PATH, help="Floating-base scene (support none/freeze).")
    robot.add_argument("--fixed-scene", default=FIXED_SCENE_PATH, help="Welded-base scene (support weld).")
    robot.add_argument("--viewer", action="store_true", help="Show the MuJoCo viewer in real time.")
    return parser.parse_args(argv)


def make_robot(args):
    scene, freeze = {"none": (args.scene, False),
                     "weld": (args.fixed_scene, False),
                     "freeze": (args.scene, True)}[args.support]
    robot = RobotInterface(MujocoBackend(scene, freeze_base=freeze, viewer=args.viewer))
    expect_free = args.support != "freeze"     # the weld scene keeps its free joint, welded by a constraint
    if robot.has_floating_base() != expect_free:
        robot.close()
        raise ValueError(f"support '{args.support}': floating base present = "
                         f"{not expect_free}, expected {expect_free} ({scene})")
    return robot


def main(argv=None):
    args = parse_args(argv)
    try:
        config = pose_controller.load_pose_config(args.poses)   # check the pose file before opening anything
        robot = make_robot(args)
    except Exception as exc:
        import traceback; traceback.print_exc()
        print(f"error: {exc}\nNo motion was started.", file=sys.stderr)
        return pose_controller.EXIT_INVALID_REQUEST
    return pose_controller.run_with_robot(args, config, robot)


if __name__ == "__main__":
    sys.exit(main())