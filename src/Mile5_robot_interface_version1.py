'''
    Robot Interface for Mile4 robot
'''

import src.Mile5_MuJoCo_Backend as backend

class RobotInterfaceError(Exception):
    pass


class RobotInterface:
    def __init__(self, backend):
        self._backend = backend.MujocoBackend()
        self._last_commands = {}          # anything the interface itself caches
        self._stopped = False
        
    def reset(self):
        try:
            self._backend.reset_simulation()
        except Exception as e:
            raise RobotInterfaceError(f"Robot reset failed: {e}") from e
        self._last_commands.clear()
    
    def stop(self):
        """Stop all motion. Further commands are refused until reset()."""
        try:
            self._backend.stop_actuators()
        except Exception as e:
            raise RobotInterfaceError(f"Robot stop failed: {e}") from e
        finally:
            self._stopped = True
            self._last_commands.clear()

def get_joint_names():
    joint_names = backend.search_joint_names()
    return return ", ".join(f"{name}" for name in joint_names)

def get_joint_state(name):
    joint_state = backend.check_joint_state(name)
    if joint_state:
        str_state = f"{name} is {joint_state["Joint typr"]}. Current position: {joint_state["Position"]}, 
                    Velocity:{joint_state["Velocity"]} driven by {joint_state["Drivers"]}"

        print(str_state)
    else:
        raise ValueError("No such a joint!")

def get_joint_limits(name):
    joint_range_str = backend.check_joint_limits
    print(joint_range_str)

def command_joint(args):
    """Command a single joint to a target position"""
    try:
        summary = backend.run_joint(args)
    except backend.JointCommandError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return backend.EXIT_INVALID_REQUEST, None

    return backend.EXIT_OK, summary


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

def step(steps):
    model, data = backend.step_forward(steps)