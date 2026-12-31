"""
Milestone 5: MuJoCo backend for the Berkeley Humanoid Lite

This is the ONLY module that imports mujoco. It knows about MjModel, MjData,
qpos/dof addresses, actuator IDs and data.ctrl, and offers robot-level operations (
joint names, joint state, limits, torque commands, stepping, reset, stop) to robot interface

It contains no controller logic: no poses, gains, sequences, CSV logs or
command-line arguements. Those belong to the controllers.
"""

import math
import os
import time

import mujoco
import numpy as np

from src.Mile5_robot_interface import RobotStopRequested

ROOT_BODY = "base"   # floating-base body of the Berkeley model
WORLD_BODY_ID = 0    # the floor belongs to the world body

_SINGLE_DOF = {int(mujoco.mjtJoint.mjJNT_HINGE), 
int(mujoco.mjtJoint.mjJNT_SLIDE)}
_JOINT_TRN = {int(mujoco.mjtTrn.mjTRN_JOINT),
int(mujoco.mjtTrn.mjTRN_JOINTINPARENT)}


class BackendError(Exception):
    """A request the MuJoCo backend cannot carry out."""

def _load_model(model_path, freeze_base):
    """ load the MJCF. With freeze_base, delete the free joint in code so the base is weld to the world, 
    without editing the officical file on disk."""
    if not os.path.isfile(model_path):
        raise BackendError(f"Model file not found: {model_path}")
    try:
        if not freeze_base:
            return mujoco.MjModel.from_xml_path(model_path)
        spec = mujoco.MjSpec.from_file(model_path)
        free_joints = [j for j in spec.joints if j.type == 
        mujoco.mjtJoint.mjJNT_FREE]
        if not free_joints:
            raise BackendError("freeze_base requested, but the model has no free joint.")

        for joint in free_joints:
            spec.delete(joint)    # a body with no joint is welded to its parent

        return spec.compile()
    except BackendError:
        raise
    except Exception as exc:
        raise BackendError(f"Could not load model {model_path}: {exc}") from exc


def _is_plain_motor(model, act_id):
    """ True if ctrl is a torque command (gain FIXED, no bias)"""
    return (int(model.actuator_gaintype[act_id]) == 
            int(mujoco.mjtGain.mjGAIN_FIXED)
            and int(model.actuator_biastype[act_id]) ==
            int(mujoco.mjtBias.mjBIAS_NONE))

class MujocoBackend:
    def __init__(self, model_path, freeze_base = False, home_keyframe=None, viewer = False):
        self.model_path = os.path.abspath(model_path)
        self.freeze_base = freeze_base
        self.model = _load_model(model_path, freeze_base)
        self.data = mujoco.MjData(self.model)

        self._home_key_id = None
        if home_keyframe is not None:
            key_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_KEY, home_keyframe)

            if key_id < 0:
                raise BackendError(f"Keyframe '{home_keyframe}' not found in model")
            self._home_key_id = key_id

        self._joints = self._build_joint_table()

        try:
            self._root = self.model.body(ROOT_BODY).id
        except KeyError:
            self._root = 1 if self.model.nbody > 1 else 0 # first body under the world

        self._viewer = None
        if viewer:
            from mujoco import viewer as mj_viewer   # imported only when needed
            self._viewer = mj_viewer.launch_passive(self.model, self.data)

        self.reset_simulation()

    # ------------------------------------------------------------------ tables
    def _build_joint_table(self):
        """name -> addresses for every named hinge/slide joint, plus its
        actuator ID when exactly one joint-transmission actuator drives it.
        MuJoCo only stores actuator -> joint, so the reverse map is built here."""

        m = self.model
        drivers = {}
        for act_id in range(m.nu):
            if int(m.actuator_trntype[act_id]) in _JOINT_TRN:
                drivers.setdefault(int(m.actuator_trnid[act_id,0]), []).append(act_id)

        table = {}
        for j in range(m.njnt):
            name = m.joint(j).name
            if not name or int(m.jnt_type[j]) not in _SINGLE_DOF:
                continue
            acts = drivers.get(j, [])
            table[name] = {
                "id": j,
                "qpos": int(m.jnt_qposadr[j]),
                "dof": int(m.jnt_dofadr[j]),
                "actuators": acts,
                "act": acts[0] if len(acts) == 1 and _is_plain_motor(m, acts[0]) else None,
            }

        return table

    def _joint(self, name):
        if name not in self._joints:
            raise BackendError(f"Unknown joint '{name}' (not a named hinge/slide joint).")

        return self._joints[name]

    def _actuated(self, name):
        entry = self._joint(name)
        if entry["act"] is None:
            n = len(entry["actuators"])
            if n == 0:
                raise BackendError(f"Joint '{name}' has no actuator.")
            if n > 1:
                raise BackendError(f"Joint '{name}' is driven by {n} actuators; exactly one is supported")

            raise BackendError(f"The actuator of '{name}' is not a plain torque motor.")
        
        return entry

    # ------------------------------------------------------------ robot queries
    def joint_names(self):
        """Joints that can be commanded (one plain motor each), in model order"""
        return [name for name, e in self._joints.items() if e["act"] is not None]

    def joint_state(self, name):
        entry = self._joint(name)
        return float(self.data.qpos[entry["qpos"]]), float(self.data.qvel[entry["dof"]])

    def joint_limits(self, name):
        """(lower, upper) position limits, or None if the joint is unlimited."""
        entry = self._joint(name)
        if not self.model.jnt_limited[entry["id"]]:
            return None
        lo, hi = (float(v) for v in self.model.jnt_range[entry["id"]])
        if lo >= hi:
            raise BackendError(f"Joint '{name}' has an invalid range [{lo}, {hi}].")
        
        return lo, hi

    def command_limits(self, name):
        """Lowest and highest torque command allowed by ctrlrange and by
        forcerange (actuator force = gain * gear * ctrl for a motor)."""

        act_id = self._actuated(name)["act"]
        m = self.model
        lo, hi = -math.inf, math.inf
        if m.actuator_ctrllimited[act_id]:
            c_lo, c_hi = (float(v) for v in m.actuator_ctrlrange[act_id])
            lo, hi = max(lo, c_lo), min(hi, c_hi)

        if m.actuator_forcelimited[act_id]:
            scale = float(m.actuator_gainprm[act_id,0] *
                                                         m.actuator_gear[act_id,0])

            if scale != 0.0:
                f_lo, f_hi = (float(v)/scale for v in m.actuator_forcerange[act_id])
                f_lo, f_hi = min(f_lo, f_hi), max(f_lo, f_hi)
                lo, hi = max(lo, f_lo), min(hi, f_hi)

        return lo, hi

    def has_floating_base(self):
        return any(int(self.model.jnt_type[j]) == int(mujoco.mjtJoint.mjJNT_FREE)
                   for j in range(self.model.njnt))

    def time(self):
        return float(self.data.time)

    def timestep(self):
        return float(self.model.opt.timestep)

    def info(self):
        """Run metadata for summaries (strings and numbers only)."""
        return {
            "backend": "mujoco",
            "mujoco_version": mujoco.__version__,
            "model": self.model_path,
            "free_joint_removed": self.freeze_base,
            "nq": int(self.model.nq),
            "nv": int(self.model.nv),
            "timestep": self.timestep(),
        }
    
    # ---------------------------------------------------------------- commands
    def set_joint_command(self, name, torque):
        self.data.ctrl[self._actuated(name)["act"]] = float(torque)

    def step(self, n_steps = 1):
        for _ in range(n_steps):
            mujoco.mj_step(self.model, self.data)
            self._monitor_update()
            if self._viewer is not None:
                self._sync_viewer()

    def reset_simulation(self):
        """Called by RobotInterface.reset(). All MuJoCo reset work happens here."""
        if self._home_key_id is None:
            mujoco.mj_resetData(self.model, self.data)          # qpos=qpos0, qvel=0, ctrl=0, time=0
        else:
            mujoco.mj_resetDataKeyframe(self.model, self.data, self._home_key_id)
        mujoco.mj_forward(self.model, self.data)                # derived quantities, no time step
        self._monitor_start()
        self._wall_t0, self._sim_t0 = time.perf_counter(), self.time()
        if self._viewer is not None:
            self._viewer.sync()

    def stop_actuators(self):
        """Put every actuator in a safe state. Safe to call more than once.
        Torque motors get zero torque; a position servo holds its joint where it is."""

        m, d = self.model, self.data
        for act_id in range(m.nu):
            is_position_servo = (int(m.actuator_biastype[act_id]) == int(mujoco.mjtBias.mjBIAS_AFFINE)
                                 and int(m.actuator_trntype[act_id]) in _JOINT_TRN)

            if is_position_servo:
                joint_id = int(m.actuator_trnid[act_id, 0])
                target = float(d.qpos[m.jnt_qposadr[joint_id]])
                if m.actuator_ctrllimited[act_id]:
                    target = float(np.clip(target, *m.actuator_ctrlrange[act_id]))
                d.ctrl[act_id] = target
            else:
                d.ctrl[act_id] = 0.0

        if self._viewer is not None and self._viewer.is_running():
            self._viewer.sync()
                 
    def close(self):
        if self._viewer is not None:
            self._viewer.close()
            self._viewer = None

    # ------------------------------------------------------------------ viewer
    def _sync_viewer(self):
        if not self._viewer.is_running():
            raise RobotStopRequested("viewer closed")
        self._viewer.sync()
        lag = (self.time() - self._sim_t0) - (time.perf_counter() - self._wall_t0)
        if lag > 0:
            time.sleep(lag)    # run in real time

    # ------------------------------------------------- support / base monitor
    def _monitor_start(self):
        self._start_pos = self.data.xpos[self._root].copy()
        self._start_quat = self.data.xquat[self._root].copy()
        self._max_drift = 0.0
        self._max_tilt = 0.0
        self._contact_steps = 0
        self._steps = 0
        self._contact_bodies = set()

    def _floor_contact_bodies(self):
        bodies = set()
        for contact in self.data.contact[:self.data.ncon]:
            b1 = self.model.geom_bodyid[contact.geom1]
            b2 = self.model.geom_bodyid[contact.geom2]
            if b1 == WORLD_BODY_ID and b2 != WORLD_BODY_ID:
                bodies.add(self.model.body(b2).name)
            elif b2 == WORLD_BODY_ID and b1 != WORLD_BODY_ID:
                bodies.add(self.model.body(b1).name)
        return bodies

    def _monitor_update(self):
        pos, quat = self.data.xpos[self._root], self.data.xquat[self._root]
        self._max_drift = max(self._max_drift, float(np.linalg.norm(pos - self._start_pos)))
        dot = min(1.0, abs(float(np.dot(quat, self._start_quat))))
        self._max_tilt = max(self._max_tilt, math.degrees(2 * math.acos(dot)))
        touching = self._floor_contact_bodies()
        if touching:
            self._contact_steps += 1
            self._contact_bodies |= touching
        self._steps += 1

    def support_report(self):
        """How far the base moved and what touched the floor since the last reset."""
        return {
            "root_body": self.model.body(self._root).name,
            "max_base_drift_mm": round(1000 * self._max_drift, 3),
            "max_base_tilt_deg": round(self._max_tilt, 3),
            "floor_contact_steps": self._contact_steps,
            "steps": self._steps,
            "floor_contact_bodies": sorted(self._contact_bodies),
            "final_base_height_m": round(float(self.data.xpos[self._root][2]), 4),
        }
