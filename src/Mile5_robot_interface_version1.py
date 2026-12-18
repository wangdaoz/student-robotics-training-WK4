'''
    Robot Interface for Mile4 robot
'''

import src.Mile5_MuJoCo_Backend as backend

def running_pose_sequence(args, config):
    """Run the pose control sequence."""
    try:
        result_flag, result_msg = backend.run_sequence(args, config, hold_others = not args.no_hold)
    except backend.JointCommandError as exc:
        print(f"error: {exc}", file=sys.stderr)
        print("No motion was started.", file=sys.stderr)
        return backend.EXIT_INVALID_REQUEST, None, None
    if result_flag == "report":
        return backend.EXIT_OK, result_flag, result_msg

    summary = result_msg
    return backend.EXIT_OK if summary["status"] == "completed" else backend.EXIT_INTERRUPTED, result_flag, summary