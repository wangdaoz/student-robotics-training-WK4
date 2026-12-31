"""
Milestone 5: Robot interface

The controllers talk only to RobotInterface. RobotInterface talks only to a
backend object passed in by the run script (today MujocoBackend). This file
does not import mujoco or the MuJoCo backend.

Methods a backend must provide (what a future hardware backend implements):
    joint_names()                  -> list of commandable joint names
    joint_state(name)              -> (position, velocity)
    joint_limits(name)             -> (lower, upper) or None if unlimited
    command_limits(name)           -> (lowest, highest) torque command
    set_joint_command(name, value) -> send one torque command
    step(n_steps)                  -> advance n control steps
    time(), timestep()             -> seconds
    reset_simulation()             -> back to the start state
    stop_actuators()               -> put every actuator in a safe state
    close()                        -> release resources (viewer, hardware link)
    has_floating_base(), support_report(), info()  -> diagnostics/metadata
A backend raises RobotStopRequested when the user stops the run (e.g. closes
the viewer); any other exception is translated into RobotInterfaceError here.
"""

import math
from collections import namedtuple

class RobotInterfaceError(Exception):
    """ a robot request failed or was refused."""

class RobotStopRequested(RobotInterfaceError):
    """ the user asked the robot to stop (viewer closed, e-stop, ...)."""

JointState = namedtuple("JointState", ["position", "velocity"])

class RobotInterface:
    def __init__(self, backend):
        self._backend = backend
        self._joint_names = self._call("read joint names", backend.joint_names)
        self._stopped = False

    def _call(self, what, fn, *argvs):
        """Run a backend call and translate its errors into robot-level errors."""
        try:
            return fn(*argvs)

        except RobotInterfaceError:
            raise             # already robot-level (e.g. stop requested)

        except Exception as exc:
            raise RobotInterfaceError(f"{what} failed: {exc}") from exc

    def _check_name(self, name):
        if name not in self._joint_names:
            raise RobotInterfaceError(f"Unknown or non-commandable joint '{name}'. "
                                       f"Known_joints: {self._joint_names}")

#---------------------------------------------queries
    def get_joint_names(self):
        return list(self._joint_names)

    def get_joint_state(self, name):
        self._check_name(name)
        position, velocity = self._call(f"read state of '{name}'", self._backend.joint_state, name)
        return JointState(position, velocity)

    def get_joint_limits(self, name):
        self._check_name(name)
        return self._call(f"read limits of '{name}'", self._backend.joint_limits, name)

    def get_command_limits(self, name):
        """(lowest, highest) torque command the actuator accepts."""
        self._check_name(name)
        return self._call(f"read command limits of '{name}'", self._backend.command_limits, name)

    def get_time(self):
        return self._call("read time", self._backend.time)

    def get_timestep(self):
        return self._call("read timestep", self._backend.timestep)

    def has_floating_base(self):
        return self._call("check floating base", self._backend.has_floating_base)

    def support_report(self):
        return self._call("read support report", self._backend.support_report)

    def describe(self):
        return self._call("read backend info", self._backend.info)

#-------------------------------------------------------------- commands
    def command_joint(self, name, command):
        """Send one torque command. Refused (not clipped) if it is invalid,
            so the controller stays responsible for saturation and logs it."""

        if self._stopped:
            raise RobotInterfaceError("Robot is stopped; call reset() before commanding joints.")

        self._check_name(name)
        if not math.isfinite(command):
            raise RobotInterfaceError(f"Command for '{name}' must be finite, got {command}.")

        lo, hi = self.get_command_limits(name)
        if not lo <= command <= hi:
            raise RobotInterfaceError(f"Command {command} for '{name}' is outside [{lo}, {hi}].")
        self._call(f"command '{name}'", self._backend.set_joint_command, name, command)

    def step(self, n_steps = 1):
        if not isinstance(n_steps, int) or n_steps < 1:
            raise RobotInterfaceError(f"step() needs a positive whole number of steps, got {n_steps!r}.")
        self._call("step", self._backend.step, n_steps)

    def reset(self):
        self._call("Robot reset", self._backend.reset_simulation)
        self._stopped = False           # reset re-enables commands

    def stop(self):
        """Stop all motion. Further commands are refused until reset()."""
        try:
            self._call("Robot stop", self._backend.stop_actuators)
        finally:
            self._stopped = True

    def close(self):
        self._call("Robot close", self._backend.close)