"""
tests for the two demos (single-joint and pose sequence)

Run from the project root:
    python -m pytest tests/ -v

The tests are in three groups:
  1. RobotInterface on a small fake backend   -> fast, no MuJoCo needed
  2. Both controllers on the fake backend      -> fast, no MuJoCo needed
  3. Both demos end to end on the Berkeley model (through the run scripts)
     -> slower; skipped automatically if the model files are not found
"""

import csv
import json
import math
import os

import pytest

from src.Mile5_robot_interface import RobotInterface, RobotInterfaceError
import src.Mile5_Joint_Controller as joint_controller
import src.Mile5_Pose_controller as pose_controller
import src.Mile5_run_joint_demo as run_joint_demo
import src.Mile5_run_pose_demo as run_pose_demo

# =============================================================================
# A fake backend: a few joints, each a damped unit mass driven by its torque.
# It has the same methods as MujocoBackend, so RobotInterface cannot tell the
# difference. This is the "small fake" the handbook suggests instead of a
# large mock framework.
# =============================================================================
FAKE_JOINTS = ["arm_right_shoulder_pitch_joint", "arm_right_shoulder_roll_joint",
               "arm_right_elbow_pitch_joint", "leg_right_hip_pitch_joint"]

class FakeBackend:
    def __init__(self):
        self.reset_simulation()

    def joint_names(self):
        return list(FAKE_JOINTS)

    def joint_state(self, name):
        return self.q[name], self.v[name]

    def joint_limits(self, name):
        return (-2.0, 2.0)

    def command_limits(self, name):
        return (-10.0, 10.0)

    def set_joint_command(self, name, torque):
        self.u[name] = torque

    def step(self, n_steps=1):
        for _ in range(n_steps):
            for j in FAKE_JOINTS:
                acc = self.u[j] - 2.0 * self.v[j]          # torque minus damping
                self.v[j] += acc * self.dt
                self.q[j] += self.v[j] * self.dt
            self.t += self.dt

    def time(self):
        return self.t

    def timestep(self):
        return self.dt

    def reset_simulation(self):
        self.dt, self.t = 0.002, 0.0
        self.q = {j: 0.0 for j in FAKE_JOINTS}
        self.v = {j: 0.0 for j in FAKE_JOINTS}
        self.u = {j: 0.0 for j in FAKE_JOINTS}

    def stop_actuators(self):
        self.u = {j: 0.0 for j in FAKE_JOINTS}

    def close(self):
        pass

    def has_floating_base(self):
        return False

    def support_report(self):
        return {"root_body": "fake", "max_base_drift_mm": 0.0, "max_base_tilt_deg": 0.0,
                "floor_contact_steps": 0, "steps": 0, "floor_contact_bodies": [],
                "final_base_height_m": 0.0}

    def info(self):
        return {"backend": "fake"}

@pytest.fixture
def fake():
    return FakeBackend()

@pytest.fixture
def robot(fake):
    return RobotInterface(fake)

@pytest.fixture(params=["fake", "mujoco"])
def any_backend(request):
    if request.param == "fake":
        return FakeBackend()
    if not os.path.isfile(run_pose_demo.MODEL_PATH):
        pytest.skip("Berkeley model not found")
    from src.Mile5_MuJoCo_Backend import MujocoBackend
    return MujocoBackend(run_pose_demo.MODEL_PATH, freeze_base=True)

def test_backend_contract(any_backend):
    names = any_backend.joint_names()
    assert names and all(isinstance(n, str) for n in names)
    q, v = any_backend.joint_state(names[0])
    assert isinstance(q, float) and isinstance(v, float)
    any_backend.set_joint_command(names[0], 0.0)
    t0 = any_backend.time()
    any_backend.step(10)
    assert any_backend.time() > t0
    any_backend.reset_simulation()
    assert any_backend.time() == 0.0

def write_poses(path, elbow_b=-0.8, move_time=0.3, hold_time=0.2):
    """Write a small pose file for the tests and return its path as a string."""
    path.write_text(
        f"move_time: {move_time}\n"
        f"hold_time: {hold_time}\n"
        "poses:\n"
        "  neutral: {arm_right_shoulder_pitch_joint: 0.0, arm_right_elbow_pitch_joint: 0.0}\n"
        f"  pose_b:  {{arm_right_shoulder_pitch_joint: 0.4, arm_right_elbow_pitch_joint: {elbow_b}}}\n"
        "sequence: [neutral, pose_b, neutral]\n")
    return str(path)

def read_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))

# =============================================================================
# 1. RobotInterface
# =============================================================================
def test_interface_reports_backend_joints(robot):
    assert robot.get_joint_names() == FAKE_JOINTS


def test_command_reaches_backend(robot, fake):
    robot.command_joint("arm_right_elbow_joint", 2.0)
    assert fake.u["arm_right_elbow_joint"] == 2.0


@pytest.mark.parametrize("name, command", [
    ("no_such_joint", 1.0),               # unknown joint
    ("arm_right_elbow_pitch_joint", 99.0),      # outside command limits
    ("arm_right_elbow_roll_joint", math.nan),  # not finite
])
def test_invalid_commands_are_refused(robot, fake, name, command):
    with pytest.raises(RobotInterfaceError):
        robot.command_joint(name, command)
    assert all(u == 0.0 for u in fake.u.values())   # nothing reached the backend


def test_stop_refuses_commands_until_reset(robot, fake):
    robot.command_joint("arm_right_elbow_pitch_joint", 5.0)
    robot.stop()
    assert fake.u["arm_right_elbow_pitch_joint"] == 0.0           # stop zeroed the torque
    with pytest.raises(RobotInterfaceError):
        robot.command_joint("arm_right_elbow_pitch_joint", 1.0)   # refused while stopped
    robot.reset()
    robot.command_joint("arm_right_elbow_pitch_joint", 1.0)       # accepted again


def test_reset_returns_to_start(robot):
    robot.command_joint("arm_right_elbow_pitch_joint", 5.0)
    robot.step(100)
    assert robot.get_joint_state("arm_right_elbow_pitch_joint").position != 0.0
    robot.reset()
    assert robot.get_time() == 0.0
    assert robot.get_joint_state("arm_right_elbow_pitch_joint") == (0.0, 0.0)


def test_backend_errors_become_interface_errors(robot, fake):
    def broken_step(n_steps):
        raise ValueError("simulated backend crash")
    fake.step = broken_step
    with pytest.raises(RobotInterfaceError, match="simulated backend crash"):
        robot.step(1)

# =============================================================================
# 2. Controllers on the fake backend
# =============================================================================
def test_joint_controller_reaches_target(robot, tmp_path):
    log = tmp_path / "joint.csv"
    args = run_joint_demo.parse_args(["--joint", "arm_right_elbow_pitch_joint", "--target", "-0.5",
                                      "--Kp", "20", "--Kd", "2", "--log-file", str(log)])
    assert joint_controller.run_with_robot(args, robot) == joint_controller.EXIT_OK

    rows = read_csv(log)
    assert len(rows) == 1001                                  # 2 s / 0.002 s steps + final row
    assert abs(float(rows[-1]["position"]) - (-0.5)) < 0.02   # settled near the target
    summary = json.loads((tmp_path / "joint.csv.meta.json").read_text())
    assert summary["stop_reason"] is None

def test_joint_controller_rejects_target_outside_range(robot, tmp_path):
    log = tmp_path / "joint.csv"
    args = run_joint_demo.parse_args(["--joint", "arm_right_elbow_joint", "--target", "5.0",
                                      "--log-file", str(log)])
    assert joint_controller.run_with_robot(args, robot) == joint_controller.EXIT_INVALID_REQUEST
    assert not log.exists()                                # rejected before any logging

def test_pose_controller_runs_sequence(robot, tmp_path):
    log = tmp_path / "pose.csv"
    poses = write_poses(tmp_path / "poses.yaml")
    args = run_pose_demo.parse_args(["--poses", poses, "--log-file", str(log)])
    config = pose_controller.load_pose_config(poses)
    assert pose_controller.run_with_robot(args, config, robot) == pose_controller.EXIT_OK

    phases = {row["phase"] for row in read_csv(log)}
    assert {"hold:neutral", "hold:pose_b"} <= phases          # every pose was visited
    summary = json.loads((tmp_path / "pose.csv.meta.json").read_text())
    assert summary["status"] == "completed"
    assert summary["held"] == ["arm_right_shoulder_roll_joint", "leg_right_hip_pitch_joint"]

def test_pose_controller_rejects_bad_target_before_motion(robot, fake, tmp_path):
    log = tmp_path / "pose.csv"
    poses = write_poses(tmp_path / "poses.yaml", elbow_b=5.0)   # outside (-2, 2)
    args = run_pose_demo.parse_args(["--poses", poses, "--log-file", str(log)])
    config = pose_controller.load_pose_config(poses)
    assert pose_controller.run_with_robot(args, config, robot) == pose_controller.EXIT_INVALID_REQUEST
    assert not log.exists()
    assert fake.t == 0.0                                        # the robot never stepped

def test_load_pose_config_rejects_unknown_pose_in_sequence(tmp_path):
    bad = tmp_path / "bad.yaml"
    bad.write_text("move_time: 0.5\nhold_time: 0.1\n"
                   "poses: {a: {arm_right_elbow_joint: 0.0}}\nsequence: [a, b]\n")
    config = pose_controller.load_pose_config(str(bad))   # file shape is fine...
    with pytest.raises(pose_controller.ControlError, match="unknown pose 'b'"):
        pose_controller.validate_poses(RobotInterface(FakeBackend()), config, 0.05)

# =============================================================================
# 3. End to end on the Berkeley model, through the run scripts
# =============================================================================
needs_model = pytest.mark.skipif(
    not (os.path.isfile(run_pose_demo.MODEL_PATH) and os.path.isfile(run_pose_demo.FIXED_SCENE_PATH)),
    reason="Berkeley Humanoid Lite MJCF files not found")


@needs_model
def test_pose_demo_weld_end_to_end(tmp_path):
    log = tmp_path / "pose.csv"
    assert run_pose_demo.main(["--support", "weld", "--log-file", str(log)]) == 0
    summary = json.loads((tmp_path / "pose.csv.meta.json").read_text())
    assert summary["status"] == "completed"
    for joint, error in summary["max_abs_error"].items():
        assert error < 0.5, f"{joint} never got close to its targets"


@needs_model
def test_pose_demo_check_support(capsys):
    assert run_pose_demo.main(["--support", "freeze", "--check-support"]) == 0
    assert "Support report" in capsys.readouterr().out


@needs_model
def test_joint_demo_end_to_end(tmp_path):
    log = tmp_path / "joint.csv"
    code = run_joint_demo.main(["--joint", "arm_right_elbow_pitch_joint", "--target", "-0.5",
                                "--Kp", "20", "--Kd", "1", "--freeze-base", "--log-file", str(log)])
    assert code == 0
    summary = json.loads((tmp_path / "joint.csv.meta.json").read_text())
    assert summary["stop_reason"] is None
    assert abs(summary["final_error"]) < 0.05


@needs_model
def test_joint_demo_rejects_unknown_joint(tmp_path):
    log = tmp_path / "joint.csv"
    assert run_joint_demo.main(["--joint", "no_such_joint", "--freeze-base",
                                "--log-file", str(log)]) == 2
    assert not log.exists()