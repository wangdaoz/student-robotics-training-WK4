'''
    Robot Interface for Mile5 robot
'''

import src.Mile5_MuJoCo_Backend as backend
from src.Mile5_MuJoCo_Backend import EXIT_INTERRUPTED, EXIT_OK, EXIT_INVALID_REQUEST, Pose_or_JointCommandError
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
            return EXIT_OK if summary["status"] == "completed" else EXIT_INTERRUPTED, result_flag, summary

        else:
            raise RobotInterfaceError("robot poses failed running with no pose arguements!")
    
    def command_joint(self):
        """Command a single joint to a target position"""
        if self._joint_argvs:
            try:
                summary = self._backend.command_joint()
                return EXIT_OK, summary
            except backend.JointCommandError as exc:
                print(f"error: {exc}", file=sys.stderr)
                return EXIT_INVALID_REQUEST, None

        else:
            raise RobotInterfaceError("robot's joint failed running with no joint arguements!")

    def get_joint_names(self):
        if self._joint_argvs or self._pose_argvs:
            try:
                joint_names = self._backend.search_joint_names()
                if joint_names:
                    joints_str = ", ".join(joint_name for joint_name in joint_names)
                    print(f"joints in that model are: {joints_str}")
                else:
                    print("No Joints!")
                    
                return EXIT_OK, joint_names
            except Pose_or_JointCommandError as exc:
                   print(f"error: {exc}", file=sys.stderr)
                   return EXIT_INVALID_REQUEST, None
        else:
            raise RobotInterfaceError("No joint arguements!")
    
    def get_joint_state(self):
        joint_name = input("Please enter the joint name: ")
        try:
            joint_state = self._backend.get_joint_state(joint_name)
            if joint_state:
                str_state = (
                    f"{joint_name} is {joint_state['Joint type']}. "
                    f"Current position: {joint_state['Position']}, "
                    f"Velocity: {joint_state['Velocity']} "
                    f"driven by {joint_state['Drivers']}"
                )
                print(str_state)
            return EXIT_OK, joint_state 
        except Pose_or_JointCommandError as exc:
            print(f"error: {exc}", file=sys.stderr)
            return EXIT_INVALID_REQUEST, {}

    def get_joint_limits(self):
        joint_name = input("Please enter the joint name: ")
        try:
            joint_range_str = self._backend.get_joint_limits(joint_name)
            print(joint_range_str)
            return EXIT_OK, joint_range_str

        except Pose_or_JointCommandError as exc:
            print(f"error: {exc}", file=sys.stderr)
            return EXIT_INVALID_REQUEST, None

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