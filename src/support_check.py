"""Checks that the test support (weld or frozen base) really holds the robot.

Used by src/pose_control.py. Measured on the Berkeley model, 3 s of zero control:
  no support: base tilts ~122 deg (the robot falls)
  weld scene: drift ~0.5 mm, tilt ~0.08 deg
  freeze:     drift 0, tilt 0 (nq/nv = 22/22)
"""

import math
import mujoco
import numpy as np

ROOT_BODY = "base"        # body 1 of the Berkeley model
WORLD_BODY_ID = 0         # the floor belongs to the world body

def has_free_joint(model):
    return any(model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE for j in range(model.njnt))

def floor_contact_bodies(model, data):
    """Names of robot bodies touching the floor (any world geom) right now."""
    bodies = set()
    for contact in data.contact[:data.ncon]:
        body1 = model.geom_bodyid[contact.geom1]
        body2 = model.geom_bodyid[contact.geom2]

        if body1 == WORLD_BODY_ID and body2 != WORLD_BODY_ID:
            robot_body = body2  # geom1 is the floor
        elif body2 == WORLD_BODY_ID and body1 != WORLD_BODY_ID:
            robot_body = body1  # geom2 is the floor
        else:
            continue  # robot touching itself: not a floor contact

        bodies.add(model.body(robot_body).name)
    return bodies

class SupportMonitor:
    """Tracks how far the base moves and whether the robot touches the floor.
    Create it AFTER mj_forward, so the base pose has been computed."""

    def __init__(self, model, data, root=ROOT_BODY):
        self.model, self.data, self.root = model, data, root
        self.start_pos = data.body(root).xpos.copy()
        self.start_quat = data.body(root).xquat.copy()
        self.max_drift = 0.0          # metres
        self.max_tilt = 0.0           # degrees
        self.contact_steps = 0
        self.steps = 0
        self.contact_bodies = set()

    def update(self):
        """Call once after every mj_step."""
        pos = self.data.body(self.root).xpos
        quat = self.data.body(self.root).xquat
        self.max_drift = max(self.max_drift, float(np.linalg.norm(pos - self.start_pos)))
        dot = min(1.0, abs(float(np.dot(quat, self.start_quat))))
        self.max_tilt = max(self.max_tilt, math.degrees(2 * math.acos(dot)))
        touching = floor_contact_bodies(self.model, self.data)
        if touching:
            self.contact_steps += 1
            self.contact_bodies |= touching
        self.steps += 1

    def report(self):
        return {
            "root_body": self.root,
            "max_base_drift_mm": round(1000 * self.max_drift, 3),
            "max_base_tilt_deg": round(self.max_tilt, 3),
            "floor_contact_steps": self.contact_steps,
            "steps": self.steps,
            "floor_contact_bodies": sorted(self.contact_bodies),
            "final_base_height_m": round(float(self.data.body(self.root).xpos[2]), 4),
        }

def check_support(model, data, seconds=3.0):
    """Support test before any motion: zero control for a few seconds."""
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)
    monitor = SupportMonitor(model, data)
    data.ctrl[:] = 0.0
    for _ in range(round(seconds / model.opt.timestep)):
        mujoco.mj_step(model, data)
        monitor.update()
    mujoco.mj_resetData(model, data)          # leave the robot at its start for the real run
    mujoco.mj_forward(model, data)
    return monitor.report()
