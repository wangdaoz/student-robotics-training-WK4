'''
    Robot Interface for Mile4 robot
'''

import src.Mile5_MuJoCo_Backend as backend
import argparse

class RobotInterfaceError(Exception):
    pass


class RobotInterface:
    def __init__(self, pose_argvs=None, joint_argvs=None, config = None):
        self._backend = backend.MujocoBackend(pose_argvs, joint_argvs, config, None, "position")
        self._pose_argvs = pose_argvs
        self._joint_argvs = joint_argvs
        self._stopped = False
        self._target_configuration = config
        
    def reset(self):
        try:
            self._backend.reset_simulation()
        except Exception as e:
            raise RobotInterfaceError(f"Robot reset failed: {e}") from e
        self._stopped = False

    def stop(self):
        """Stop all motion. Further commands are refused until reset()."""
        try:
            self._backend.stop_actuators()
        except Exception as e:
            raise RobotInterfaceError(f"Robot stop failed: {e}") from e
        finally:
            del self._pose_argvs
            del self._joint_argvs
            self._pose_argvs = None
            self._joint_argvs = None

    def stop_a_joint(self):
        """ Stop the controlled joint(its actuator)"""
        try:
            self._backend().stop_joint()
        except Exception as e:
            raise RobotInterfaceError(f"Robot stop failed: {e}") from e
        finally:
            del self._joint_argvs
            self._joint_argvs = None

    def running_pose_sequence(self):
        """Run the pose control sequence."""
        if self._pose_argvs:
            try:
                result_flag, result_msg = self._backend.run_poses()
            except Exception as exc:
                print(f"error: {exc}", file=sys.stderr)
                print("No motion was started.", file=sys.stderr)
                return backend.EXIT_INVALID_REQUEST, None, None
            if result_flag == "report":
                return backend.EXIT_OK, result_flag, result_msg

            summary = result_msg
            return backend.EXIT_OK if summary["status"] == "completed" else backend.EXIT_INTERRUPTED, result_flag, summary

        else:
            raise RobotInterfaceError("robot poses failed running with no pose arguements!")
    
    def command_joint(self):
        """Command a single joint to a target position"""
        if self._joint_argvs:
            try:
                summary = self._backend.command_joint()
                return backend.EXIT_OK, summary
            except backend.JointCommandError as exc:
                print(f"error: {exc}", file=sys.stderr)
                return backend.EXIT_INVALID_REQUEST, None

        else:
            raise RobotInterfaceError("robot's joint failed running with no joint arguements!")
def get_joint_names():
    joint_names = backend.search_joint_names()
    return ", ".join(f"{name}" for name in joint_names)

def get_joint_state(name):
    joint_state = backend.check_joint_state(name)
    if joint_state:
        str_state = f"{name} is {joint_state["Joint typr"]}. Current position: {joint_state["Position"]}, Velocity:{joint_state["Velocity"]} driven by {joint_state["Drivers"]}"

        print(str_state)
    else:
        raise ValueError("No such a joint!")

def get_joint_limits(name):
    joint_range_str = backend.check_joint_limits
    print(joint_range_str)

def step(steps):
    model, data = backend.step_forward(steps)