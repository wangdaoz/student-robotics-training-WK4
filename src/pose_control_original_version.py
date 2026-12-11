'''
Move from one independently controlled joint to a small subsystem. Prefer one arm: shoulder pitch/roll and elbow,
or another clearly justified set.
'''
from src.position_controller_revised_version import load_model, resolve_joint, validate_target
import argparse
import mujoco
import sys
import yaml
import os

POSES_PATH = os.path.join(os.path.dirname(__file__), "..", "config", "poses.yaml")
MODEL_PATH = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", 
                            "models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf", 
                            "bhl_scene.xml"))
FIXED_SCENE_PATH = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", 
                            "models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf", 
                            "bhl_fixed_base_test.xml"))

def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scene", type=str, default=FIXED_SCENE_PATH,
                        help="Path to the fixed scene XML file. Default: bhl_fixed_base_test.xml"
    )
    parser.add_argument("--poses", type=str, default=POSES_PATH,
                        help="Path to the poses YAML file. Default: poses.yaml"
    )
    parser.add_argument("--margin", type=float, default=0.05,
                        help="Safety margin from each joint limit. Targets inside the margin "
                             "if the joint enters the margin during the run it is recorded as a warning "
                             "(the command is not cut, because P control already pushes away from the limit)."
    )
def check_pose_structure(config):
    errors = []
    poses = config.get('poses', {})
    sequence = config.get('sequences', [])

    if not sequence:
        return ["The sequence of poses is empty!"]

    # Check 1: every pose in the sequence is defined in the poses dictionary
    for pose_name in sequence:
        if pose_name not in poses:
            errors.append(f"sequence uses unknown pose '{pose_name}'; defined: {list(poses)}")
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
def check_joint_actuator_existence(config, model):
    errors = []
    poses = config.get('poses', {})
    joints = list(poses.values())[0].keys()  # get the joint names from the first pose

    for joint in joints:
        joint_id, actuator_id = resolve_joint(model, joint)
        if joint_id is None:
            errors.append(f"joint '{joint}' does not exist in the model")
        elif actuator_id is None:
            errors.append(f"joint '{joint}' does not have an actuator in the model")
    
    return errors

def check_target_validity(config, model, args):
    errors = []
    poses = config.get('poses', {})
    margin = args.margin
    for pose_name, pose in poses.items():
        for joint_name, target in pose.items():
            joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
            safe_lo, safe_hi = validate_target(model.joint_id, joint_name, target, margin)
            if safe_lo is None or safe_hi is None:
                errors.append(f"pose '{pose_name}', joint '{joint_name}': target {target} is outside the joint Limits "
                f"(safe range: [{model.jnt_range[joint_id][0]}, {model.jnt_range[joint_id][1]}]) or the target is infinite/NaN.")
    return errors

def main(argv=None):
    args = parse_args(argv)
    with open(args.poses) as f:
        config = yaml.safe_load(f)
    pose_errors = check_pose_structure(config)
    if pose_errors:
        print("\n".join(pose_errors), file=sys.stderr)
        sys.exit(1)
    model = load_model(args.scene)
    joint_actuator_errors = check_joint_actuator_existence(config, model)
    if joint_actuator_errors:
        print("\n".join(joint_actuator_errors), file=sys.stderr)
        sys.exit(1)
    target_validity_errors = check_target_validity(config, model, args)
    if target_validity_errors:
        print("\n".join(target_validity_errors), file=sys.stderr)
        sys.exit(1)