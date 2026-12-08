'''
Move from one independently controlled joint to a small subsystem. Prefer one arm: shoulder pitch/roll and elbow,
or another clearly justified set.
'''
import sys
import yaml
import os

POSES_PATH = os.path.join(os.path.dirname(__file__), "..", "config", "poses.yaml")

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

with open(POSES_PATH) as f:
    config = yaml.safe_load(f)
errors = check_pose_structure(config)
if errors:
    print("\n".join(errors), file=sys.stderr)
    sys.exit(1)