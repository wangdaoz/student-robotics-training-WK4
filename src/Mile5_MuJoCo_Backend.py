"""
   Milestone 5: Separate Robot Application Logic from MuJoCo
   MuJoCo backend for the robot application Logic. This file contains the MuJoCo-specific code that is used by the robot 
   application.
"""

import csv
import json
import math
import os
import time
import sys

import mujoco
import numpy as np

MODEL_PATH = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", 
                            "models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf", 
                            "bhl_scene.xml"))
FIXED_SCENE_PATH = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", 
                            "models/berkeley/Berkeley-Humanoid-Lite-Assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf", 
                            "bhl_fixed_base_test.xml"))
EXIT_INTERRUPTED = 130

JOINT_TRANSMISSION_TYPES = {int(mujoco.mjtTrn.mjTRN_JOINT), int(mujoco.mjtTrn.mjTRN_JOINTINPARENT)}
SINGLE_DOF_JOINT_TYPES = {int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE)}
SUPPORTS = {                      # name: (scene file, remove free joint?)
    "none":   (MODEL_PATH, False),
    "weld":   (FIXED_SCENE_PATH, False),
    "freeze": (MODEL_PATH, True),
}

EXIT_OK = 0
EXIT_INVALID_REQUEST = 2

# mjtJoint enum -> (readable label, #qpos slots, #qvel/dof slots)
JOINT_TYPE_INFO = {
    mujoco.mjtJoint.mjJNT_FREE:   ("free (floating base)", 7, 6),
    mujoco.mjtJoint.mjJNT_BALL:   ("ball", 4, 3),
    mujoco.mjtJoint.mjJNT_SLIDE:  ("slide", 1, 1),
    mujoco.mjtJoint.mjJNT_HINGE:  ("hinge", 1, 1),
}

class JointCommandError(Exception):
    """An invalid request: rejected before any simulation or logging happens."""

class Pose_or_JointCommandError(Exception):
    """An invalid request: pose command or joint command is incorrect"""

class StopRun(Exception):
    """Raised inside the loop when the user closes the viewer."""

class MujocoBackend:
    def __init__(self, pose_argvs = None, joint_argvs = None, config = None, home_keyframe=None, actuator_mode="position"):
        self._pose_argvs = pose_argvs
        self._joint_argvs = joint_argvs
        self._target_config = config
        self._actuator_mode = actuator_mode      # "position" or "torque", match your MJCF <actuator> type
        self._home_key_id = None
        self.model = None
        self.data = None
        if pose_argvs:
            try:
                model_path = SUPPORTS[pose_argvs.support][0]
                self.model = mujoco.MjModel.from_xml_path(model_path)
            except Exception as e:
                raise Pose_or_JointCommandError(e)

        elif joint_argvs:
            try:
                self.model = mujoco.MjModel.from_xml_path(joint_argvs.model)
            except Exception as e:
                JointCommandError(e)
        else:
            self.model = None
            raise ValueError(f"joint arguements '{joint_argvs}' and pose arguements '{pose_argvs}' not exist!")
        if self.model:
            self.data = mujoco.MjData(self.model)
        
        if home_keyframe is not None:
            key_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_KEY, home_keyframe)
            if key_id < 0:
                raise ValueError(f"Keyframe '{home_keyframe}' not found in model")
            self._home_key_id = key_id

        # ... joint-name -> qpos address / actuator ID tables ...
    def run_poses(self):
        if self._pose_argvs != None and self._target_config != None:
            result_flag, result_msg = run_sequence(self._pose_argvs, self._target_config, not self._pose_argvs.no_hold)
        else:
            result_flag, result_msg = None, None
        
        return result_flag, result_msg

    def command_joint(self):
        if self._joint_argvs:
           summary = run_joint(self._joint_argvs)
           return summary
        else:
            raise JointCommandError("the request is rejected with no relevant arguements!")
        
    def reset_simulation(self):
        """Called by RobotInterface.reset(). All MuJoCo reset work happens here."""
        if self._home_key_id is None:
            mujoco.mj_resetData(self.model, self.data)          # qpos=qpos0, qvel=0, ctrl=0, time=0
        else:
            mujoco.mj_resetDataKeyframe(self.model, self.data, self._home_key_id)
        mujoco.mj_forward(self.model, self.data)

    def stop_actuators(self):
        """Put every actuator in a safe state. Safe to call more than once."""
        if self._actuator_mode == "position":
            # Hold each joint where it is now: ctrl target = current joint position
            for act_id in range(self.model.nu):
                joint_id = self.model.actuator_trnid[act_id, 0]
                qpos_adr = self.model.jnt_qposadr[joint_id]
                target = self.data.qpos[qpos_adr]
                if self.model.actuator_ctrllimited[act_id]:
                    low, high = self.model.actuator_ctrlrange[act_id]
                    target = np.clip(target, low, high)
                self.data.ctrl[act_id] = target
        else:
            # Torque actuators: no torque at all
            self.data.ctrl[:] = 0.0

    def stop_joint(self):
        if self._joint_argvs:
            joint_name = self._joint_argvs.joint
            joint_id, act_id = resolve_joint(self.model, joint_name)
            if self._actuator_mode == "position":
                qpos_adr = self.model.jnt_qposadr[joint_id]
                target = self.data.qpos[qpos_adr]
                if self.model.actuator_ctrllimited[act_id]:
                    low, high = self.model.actuator_ctrlrange[act_id]
                target = np.clip(target, low, high)
                self.data.ctrl[act_id] = target

            else:
            # Torque actuators: no torque at all
                self.data.ctrl[act_id] = 0.0
        else:
            raise JointCommandError("No joint arguements")
    #------ return Information about the module
    def search_joint_names(self):
        joint_names = []
        if self.model and self.data:
            for j_id in range(self.model.njnt):
                joint_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, j_id)
                joint_names.append(joint_name)
            return joint_names
        else:
            raise Pose_or_JointCommandError("Model path is not accessible from command!")

    def get_joint_state(self, name):
        if self.model:
            joint_state = check_joint_state(name, self.model, self.data)
            return joint_state
        else:
            raise Pose_or_JointCommandError("Model path is not accessible from command!")

    def get_joint_limits(self, name):
        if self.model:
            joint_range_str = check_joint_limits(name, self.model, self.data)
            return joint_range_str
        else:
            raise Pose_or_JointCommandError("Model path is not accessible from command!")

def control_bounds(model, act_id, max_control):
    """Lowest and highest ctrl allowed: the user limit, ctrlrange and forcerange."""
    lo, hi = -max_control, max_control
    if model.actuator_ctrllimited[act_id]:
        c_lo, c_hi = model.actuator_ctrlrange[act_id]
        lo, hi = max(lo, c_lo), min(hi, c_hi)
    if model.actuator_forcelimited[act_id]:
        scale = model.actuator_gainprm[act_id, 0] * model.actuator_gear[act_id, 0]
        f_lo, f_hi = model.actuator_forcerange[act_id]
        lo, hi = max(lo, f_lo / scale), min(hi, f_hi / scale)
    return float(lo), float(hi)

def bounded_control(target, position, velocity, Kp, Kd, u_lo, u_hi):
    """P (Kd = 0) or PD control, clipped to [u_lo, u_hi].
    Returns the clipped control, the raw control and the error, so
    saturation shows in the log instead of being hidden."""
    error = target - position
    u_raw = Kp * error - Kd * velocity
    u = min(max(u_raw, u_lo), u_hi)
    return u, u_raw, error

# ------------------------------------------------ Model loading
def load_model(model_path, freeze_base):
    if not os.path.isfile(model_path):
        raise JointCommandError(f"Model file not found: {model_path}")
    if not freeze_base:
        return mujoco.MjModel.from_xml_path(model_path)
 
    spec = mujoco.MjSpec.from_file(model_path)
    free_joints = [j for j in spec.joints if j.type == mujoco.mjtJoint.mjJNT_FREE]
    if not free_joints:
        raise JointCommandError("--freeze-base requested, but the model has no free joint.")
    for joint in free_joints:
        spec.delete(joint)  # body with no joint is welded to its parent (the world)
    return spec.compile()

def build_actuator_index(model):
    """Reverse map: joint_id -> list of actuator names driving it.
    Built by scanning every actuator once -- MuJoCo only stores the
    actuator->joint direction natively, so the reverse direction has
    to be assembled here, not assumed from naming conventions."""

    joint_to_actuators = {}
    for ac_id in range(model.nu):
        if int(model.actuator_trntype[ac_id]) not in JOINT_TRANSMISSION_TYPES:
            continue
        
        j_id = model.actuator_trnid[ac_id, 0]
        ac_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, ac_id)
        joint_to_actuators.setdefault(j_id,[]).append(ac_name)

    return joint_to_actuators

# --------------------------------------------------------------------------- validation
def resolve_joint(model, joint_name):
    """Return (joint_id, actuator_id) or raise JointCommandError."""
    joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
    if joint_id == -1: # must be checked BEFORE using joint_id as an index (-1 = last joint!)
        raise JointCommandError(f"Unknown joint '{joint_name}'.")
    if int(model.jnt_type[joint_id]) not in SINGLE_DOF_JOINT_TYPES:
        raise JointCommandError(
            f"Joint '{joint_name}' is not a single-DOF hinge/slide joint "
            f"(type {mujoco.mjtJoint(model.jnt_type[joint_id]).name}).")

    actuator_names = build_actuator_index(model).get(joint_id, [])
    if not actuator_names:
        raise JointCommandError(f"Joint '{joint_name}' has no actuator (non-actuated joint).")
    if len(actuator_names) > 1:
        raise JointCommandError(f"Joint '{joint_name}' is driven by {len(actuator_names)} actuators {actuator_names}; "
            "this tool supports exactly one actuator per joint.")

    act_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_names[0])
    gain_type = int(model.actuator_gaintype[act_id])
    bias_type = int(model.actuator_biastype[act_id])
    # Note: biasprm may hold leftover values from <default> classes; MuJoCo ignores
    # them when biastype is NONE, so the type fields are what decide this.
    if gain_type != int(mujoco.mjtGain.mjGAIN_FIXED) or bias_type != int(mujoco.mjtBias.mjBIAS_NONE):
        raise JointCommandError(
            f"Actuator for '{joint_name}' is not a plain motor (gain/bias types "
            f"{gain_type}/{bias_type}); its ctrl is not a torque command."
            "Kp * error cannot be written into it.")
    return joint_id, act_id

def validate_target(model, joint_id, joint_name, target, margin):
    if not math.isfinite(target):
        raise JointCommandError(f"Target must be finite, got {target}.")
    if not model.jnt_limited[joint_id]:
        raise JointCommandError(f"Joint '{joint_name}' has no range; refusing to command it.")
    lo, hi = (float(v) for v in model.jnt_range[joint_id])
    if lo >= hi:
        raise JointCommandError(f"Joint '{joint_name}' has an invalid range [{lo}, {hi}].")
    safe_lo, safe_hi = lo + margin, hi - margin
    if not safe_lo <= target <= safe_hi:
        raise JointCommandError(
            f"Target {target} is outside the safe range of '{joint_name}': "
            f"[{safe_lo:.4f}, {safe_hi:.4f}] (joint range [{lo:.4f}, {hi:.4f}], margin {margin}).")
    return safe_lo, safe_hi

def validate_max_control(model, act_id, max_control):
    """The controller may output anything in [-max_control, +max_control], so BOTH
    ends must be legal. ctrlrange bounds the value written to data.ctrl; forcerange
    bounds the actuator output, which for a motor is gain * gear * ctrl.
    A range with *limited == 0 means 'not limited'."""
    if not math.isfinite(max_control) or max_control <= 0:
        raise JointCommandError(f"--max-control must be a positive finite magnitude, got {max_control}.")

    if model.actuator_ctrllimited[act_id]:
        c_lo, c_hi = (float(v) for v in model.actuator_ctrlrange[act_id])
        if not (c_lo <= -max_control and max_control <= c_hi):
            raise JointCommandError(
                f"--max-control {max_control} allows commands outside ctrlrange [{c_lo}, {c_hi}].")

    if model.actuator_forcelimited[act_id]:
        gain = float(model.actuator_gainprm[act_id, 0])
        gear = float(model.actuator_gear[act_id, 0])
        force = abs(gain * gear * max_control)
        f_lo, f_hi = (float(v) for v in model.actuator_forcerange[act_id])
        if not (f_lo <= -force and force <= f_hi):
            raise JointCommandError(
                f"--max-control {max_control} produces actuator force up to {force} "
                f"(gain {gain}, gear {gear}), outside forcerange [{f_lo}, {f_hi}]; "
                "MuJoCo would silently clamp it and the log would not show the real torque.")

def validate_proportional_gain(Kp):
    if not math.isfinite(Kp) or Kp <= 0:
        raise JointCommandError(f"--Kp must be a positive finite gain value, got {Kp}.")

def validate_duration(duration):
    if not math.isfinite(duration) or not 0 < duration <= 30:
        raise JointCommandError(f"Duration must be finite and in (0, 30] s, got {duration}.")

def validate_margin(margin):
    if not math.isfinite(margin) or margin < 0:
        raise JointCommandError(f"--margin must be a finite value >= 0, got {margin}.")

#----- joint experiments

def classify(model, actuator_id):
    """Return (type_name, meaning_of_ctrl, kp, kv) for actuator i."""
    gaintype = model.actuator_gaintype[actuator_id]
    biastype = model.actuator_biastype[actuator_id]
    gain = model.actuator_gainprm[actuator_id, 0]
    b0, b1, b2 = model.actuator_biasprm[actuator_id, :3]
 
    if gaintype != mujoco.mjtGain.mjGAIN_FIXED:
        return "other (gaintype is not FIXED)", "see MuJoCo docs", None, None
 
    if biastype == mujoco.mjtBias.mjBIAS_NONE:
        return "motor", "torque/force (multiplied by gear)", None, None
 
    if biastype == mujoco.mjtBias.mjBIAS_AFFINE:
        # position servo:  gain = kp, bias = -kp*q - kv*qvel
        if b1 != 0 and abs(b1 + gain) < 1e-9:
            return "position servo", "target joint position (rad)", gain, -b2
        # velocity servo:  gain = kv, bias = -kv*qvel
        if b1 == 0 and abs(b2 + gain) < 1e-9:
            return "velocity servo", "target joint velocity (rad/s)", None, gain
 
    return "general (custom)", "read gainprm/biasprm yourself", None, None

def run_joint(args):
    validate_margin(args.margin)
    validate_proportional_gain(args.Kp)
    validate_duration(args.duration)
    model = load_model(args.model, args.freeze_base)
    joint_id, act_id = resolve_joint(model, args.joint)
    u_lo, u_hi = control_bounds(model, act_id, args.max_control)
    safe_lo, safe_hi = validate_target(model, joint_id, args.joint, args.target, args.margin)
    validate_max_control(model, act_id, args.max_control)
# ---- everything below runs only for a fully validated request ----

    if args.log_file is None:
        args.log_file = os.path.join(
            "evidence", "logs", f"mile3_{args.joint}_t{args.target:g}_kp{args.Kp:g}.csv")

    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    qpos_addr = model.jnt_qposadr[joint_id]
    qvel_addr = model.jnt_dofadr[joint_id]
    initial_pos = float(data.qpos[qpos_addr])
    n_steps = int(round(args.duration / model.opt.timestep))
    
    os.makedirs(os.path.dirname(os.path.abspath(args.log_file)), exist_ok=True)

    # Limit-margin handling: the target is inside the safe range, so whenever the
    # joint is in the margin, Kp*error already pushes it AWAY from the limit.
    # Cutting the command there would remove the restoring torque, so we only
    # record it (a joint may also legitimately START in the margin, e.g. at 0).
    margin_warning = None
    if not safe_lo <= initial_pos <= safe_hi:
        margin_warning = f"joint started inside the limit margin (position {initial_pos:.4f})"
    left_margin = margin_warning is None
    stop_reason = None     # set if the simulation becomes non-finite
    saturated_steps = 0 

    def compute_control(pos, vel):
        """P control with saturation. Returns (raw, applied, saturated)."""
        nonlocal margin_warning, left_margin, stop_reason
        if not (math.isfinite(pos) and math.isfinite(vel)):
            if stop_reason is None:
                stop_reason = f"non-finite state at t={data.time:.3f}s (simulation unstable)"
            return 0.0, 0.0, False
        inside = safe_lo <= pos <= safe_hi
        if inside:
            left_margin = True
        elif left_margin and margin_warning is None:
            margin_warning = (f"joint entered the limit margin at t={data.time:.3f}s "
                              f"(position {pos:.4f}, safe range [{safe_lo:.4f}, {safe_hi:.4f}])")
        raw = args.Kp * (args.target - pos)
        applied = float(np.clip(raw, -args.max_control, args.max_control))
        return raw, applied, applied != raw

    with open(args.log_file, "w", newline="") as f:
        writer = csv.writer(f)
        # Each row: the state measured at `time` and the control computed from that
        # state, which is then applied during the following timestep.
        writer.writerow(["time", "joint", "target", "position", "velocity", "error", "raw_control", "applied_control", "saturated"])
 
        def step_and_log(do_step):
            nonlocal saturated_steps
            pos = float(data.qpos[qpos_addr])
            vel = float(data.qvel[qvel_addr])
            raw, applied, saturated = compute_control(pos, vel)
            saturated_steps += saturated
            data.ctrl[act_id] = applied
            writer.writerow([f"{data.time:.6f}", args.joint, args.target, pos, vel,
                             args.target - pos, raw, applied, int(saturated)])
            if do_step and stop_reason is None:
                mujoco.mj_step(model, data)
        
        for _ in range(n_steps):
            pos = float(data.qpos[qpos_addr])
            vel = float(data.qvel[qvel_addr])
            u, u_raw, error = bounded_control(args.target, pos, vel, args.Kp, args.Kd, u_lo, u_hi)
            saturated = u != u_raw
            data.ctrl[act_id] = u
            mujoco.mj_step(model, data)
            writer.writerow([f"{data.time:.6f}", args.joint, args.target, pos, vel,
                             args.target - pos, u_raw, u, int(saturated)])
        else:
            step_and_log(do_step=False)  # final measured state
    
    final_pos = float(data.qpos[qpos_addr])
    summary = {
        "argv": sys.argv,
        "joint": args.joint,
        "target": args.target,
        "Kp": args.Kp,
        "max_control": args.max_control,
        "duration": args.duration,
        "margin": args.margin,
        "freeze_base": args.freeze_base,
        "model": os.path.abspath(args.model),
        "mujoco_version": mujoco.__version__,
        "timestep": model.opt.timestep,
        "steps": n_steps,
        "joint_range": [float(v) for v in model.jnt_range[joint_id]],
        "initial_position": initial_pos,
        "final_position": final_pos,
        "final_error": args.target - final_pos,
        "saturated_steps": saturated_steps,
        "limit_margin_warning": margin_warning,
        "stop_reason": stop_reason,
        "log_file": args.log_file,
    }

    return summary

# --------------------------------------------------------------------------- support check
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

#--------------------------------------------------------------------------- Pose Controller Operations

# ----- hold the joints do not commond
def choose_held_joints(actuated_joints, commanded_joints):
    return [joint for joint in actuated_joints if joint not in commanded_joints]

def record_hold_targets(data, held):
    return {joint: float(data.joint(joint).qpos[0]) for joint in held}

def find_actuated_joints(model):
    """Return {joint name: actuator id} for every joint driven by an actuator,
    in the model's joint order."""
    joint_to_act = {}
    for joint_id in sorted(build_actuator_index(model)):
        name = model.joint(int(joint_id)).name
        _, act_id = resolve_joint(model, name)   # raises if not exactly one plain motor
        joint_to_act[name] = act_id
    return joint_to_act

def check_pose_structure(config):
    errors = []
    poses = config.get('poses', {})
    sequence = config.get('sequence', [])

    if not sequence:
        return ["The sequence of poses is empty!"]

    # Check 1: every pose in the sequence is defined in the poses dictionary
    for pose_name in sequence:
        if pose_name not in poses:
            errors.append(f"sequence uses unknown pose '{pose_name}'; defined: {list(poses)}")

    for pose_name, pose in poses.items():
        if not isinstance(pose, dict) or not pose:
            errors.append(f"pose '{pose_name}' must be a non-empty mapping of joint: target")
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

def validate_poses(model, config, joint_to_act, margin):
    """Check everything about the poses. Collect all problems, then raise once."""
    errors = check_pose_structure(config)
    if errors:
        raise JointCommandError("invalid pose file:\n  " + "\n  ".join(errors))

    for pose_name, pose in config["poses"].items():
        for joint, target in pose.items():
            if joint not in joint_to_act:
                errors.append(f"pose '{pose_name}': '{joint}' is not an actuated joint")
                continue
            if isinstance(target, bool) or not isinstance(target, (int, float)):
                errors.append(f"pose '{pose_name}': target for '{joint}' is not a number ({target!r})")
                continue
            try:
                validate_target(model, model.joint(joint).id, joint, float(target), margin)
            except JointCommandError as exc:
                errors.append(f"pose '{pose_name}': {exc}")
    if errors:
        raise JointCommandError("invalid pose targets:\n  " + "\n  ".join(errors))

def validate_gains(args):
    for name in ("Kp", "hold_Kp", "control", "hold_control"):
        value = getattr(args, name)
        if not math.isfinite(value) or value <= 0:
            raise JointCommandError(f"--{name.replace('_', '-')} must be positive and finite, got {value}.")
    for name in ("Kd", "hold_Kd", "margin"):
        value = getattr(args, name)
        if not math.isfinite(value) or value < 0:
            raise JointCommandError(f"--{name.replace('_', '-')} must be >= 0 and finite, got {value}.")
    if args.log_every < 1:
        raise JointCommandError(f"--log-every must be >= 1, got {args.log_every}.")


def build_segments(config, start):
    """First move from the measured start to the first pose, then pose to pose.
    Each segment starts from the previous segment's goal (the commanded target),
    so the target never jumps."""
    poses, sequence = config["poses"], config["sequence"]
    segments = []
    previous_goal, previous_name = start, "start"
    for name in sequence:
        goal = {j: float(v) for j, v in poses[name].items()}
        segments.append({"move": f"move:{previous_name}->{name}", "hold": f"hold:{name}",
                         "start": previous_goal, "goal": goal})
        previous_goal, previous_name = goal, name
    return segments

# --------------------------------------------------------------------------- timeline

def smoothstep(s):
    """0 -> 1 with zero slope at both ends, so targets start and stop gently."""
    return 3 * s * s - 2 * s * s * s
    
#----- Run sequence of poses
def run_sequence(argvs, config, hold_others=True):
    # ---- 1. validate everything before any simulation step
    validate_gains(argvs)
    scene, freeze = SUPPORTS[argvs.support]
    model = load_model(scene, freeze)
    joint_to_act = find_actuated_joints(model)

    expect_free = argvs.support != "freeze"
    if has_free_joint(model) != expect_free:
        raise JointCommandError(f"support '{argvs.support}': free joint present = "
                                f"{has_free_joint(model)}, expected {expect_free} ({scene})")
    print(f"support: {argvs.support}  nq={model.nq} nv={model.nv}")

    validate_poses(model, config, joint_to_act, argvs.margin)

    commanded = list(config["poses"][config["sequence"][0]])  # keeps the YAML order
    held = choose_held_joints(list(joint_to_act), set(commanded)) if hold_others else []

    # ---- 2. ONE MjData for everything. mj_forward computes the base pose
    #         (xpos/xquat) before the support monitor reads it.
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)
    if argvs.check_support:
        report = check_support(model, data)
        print(json.dumps(report, indent=2))
        return "report", report
    monitor = SupportMonitor(model, data)    # watches the same data the loop steps

    print(f"{len(joint_to_act)} actuated joints: commanding {len(commanded)}, holding {len(held)}")

    # ---- 2. set up the simulation and per-joint settings
    qadr = {j: model.jnt_qposadr[model.joint(j).id] for j in joint_to_act}
    vadr = {j: model.jnt_dofadr[model.joint(j).id] for j in joint_to_act}
    act = joint_to_act

    gains = {j: (argvs.Kp, argvs.Kd) for j in commanded}
    gains.update({j: (argvs.hold_Kp, argvs.hold_Kd) for j in held})
    bounds = {j: control_bounds(model, act[j], argvs.control) for j in commanded}
    bounds.update({j: control_bounds(model, act[j], argvs.hold_control) for j in held})

    start = {j: float(data.qpos[qadr[j]]) for j in commanded}
    hold_target = record_hold_targets(data, held)
    segments = build_segments(config, start)

    dt = model.opt.timestep
    n_move = max(1, round(config["move_time"] / dt))
    n_hold = round(config["hold_time"] / dt)

    # ---- 3. statistics for the summary
    max_error = {j: 0.0 for j in commanded}
    saturated_steps = {j: 0 for j in commanded}
    hold_end_error = {}  # pose name -> {joint: error at the end of its hold}
    held_max_dev = {j: 0.0 for j in held}

    status = "completed"
    step = 0
    os.makedirs(os.path.dirname(os.path.abspath(argvs.log_file)), exist_ok=True)

    viewer = None
    if argvs.viewer:
        from mujoco import viewer as mj_viewer  # imported only when needed
        viewer = mj_viewer.launch_passive(model, data)
    wall_start = time.perf_counter()

    with open(argvs.log_file, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time", "phase", "joint", "target", "position", "velocity",
                         "error", "control", "control_raw", "saturated"])

        def control_step(targets, phase):
            nonlocal step
            log_now = step % argvs.log_every == 0
            # read all states, compute all controls, write all controls
            for j, target in targets.items():
                q, dq = float(data.qpos[qadr[j]]), float(data.qvel[vadr[j]])
                u, u_raw, error = bounded_control(target, q, dq, *gains[j], *bounds[j])
                data.ctrl[act[j]] = u
                max_error[j] = max(max_error[j], abs(error))
                saturated = u != u_raw
                saturated_steps[j] += saturated
                if log_now:
                    writer.writerow([f"{data.time:.4f}", phase, j, f"{target:.6f}", f"{q:.6f}",
                                     f"{dq:.6f}", f"{error:.6f}", f"{u:.6f}", f"{u_raw:.6f}",
                                     int(saturated)])
            for j in held:
                q, dq = float(data.qpos[qadr[j]]), float(data.qvel[vadr[j]])
                u, _, _ = bounded_control(hold_target[j], q, dq, *gains[j], *bounds[j])
                data.ctrl[act[j]] = u
                held_max_dev[j] = max(held_max_dev[j], abs(q - hold_target[j]))

            mujoco.mj_step(model, data)  # ONE step for all joints
            monitor.update()
            step += 1

            if viewer is not None:
                if not viewer.is_running():
                    raise StopRun("viewer closed")
                viewer.sync()
                lag = data.time - (time.perf_counter() - wall_start)
                if lag > 0:
                    time.sleep(lag)

        try:
            for i, seg in enumerate(segments, start=1):
                for k in range(n_move):
                    s = smoothstep((k + 1) / n_move)
                    targets = {j: seg["start"][j] + s * (seg["goal"][j] - seg["start"][j])
                               for j in commanded}
                    control_step(targets, seg["move"])
                for _ in range(n_hold):
                    control_step(seg["goal"], seg["hold"])
                hold_end_error[f"{i}. {seg['hold']}"] = {  # numbered: a pose can repeat
                    j: seg["goal"][j] - float(data.qpos[qadr[j]]) for j in commanded}
        except KeyboardInterrupt:
            status = "interrupted (Ctrl+C)"
        except StopRun as exc:
            status = f"interrupted ({exc})"
        finally:
            data.ctrl[:] = 0.0  # stop commanding: the robot goes limp, nothing keeps pushing
            if viewer is not None:
                viewer.close()

    # ---- 4. summary and metadata
    summary = {
        "status": status,
        "argv": sys.argv,
        "pose_file": os.path.abspath(argvs.poses),
        "sequence": config["sequence"],
        "move_time": config["move_time"],
        "hold_time": config["hold_time"],
        "support_mode": argvs.support,
        "scene": os.path.abspath(scene),
        "free_joint_removed": freeze,
        "nq": model.nq,
        "nv": model.nv,
        "mujoco_version": mujoco.__version__,
        "timestep": dt,
        "steps": step,
        "commanded": commanded,
        "gains": {"Kp": argvs.Kp, "Kd": argvs.Kd, "control": argvs.control},
        "held": held,
        "hold_gains": {"Kp": argvs.hold_Kp, "Kd": argvs.hold_Kd, "control": argvs.hold_control},
        "max_abs_error": max_error,
        "saturated_fraction": {j: saturated_steps[j] / max(step, 1) for j in commanded},
        "hold_end_error": hold_end_error,
        "held_max_deviation": held_max_dev,
        "log_file": os.path.abspath(argvs.log_file),
        "support": monitor.report(),
    }
    return "Summary", summary

#------ return Information about the module

def search_joint_names(model):
    data = mujoco.MjData(model)
    joint_names=set()
    for j_id in range(model.njnt):
        joint_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j_id)
        joint_names.add(joint_name)
    return joint_names

def format_slice(values):
    """Format a qpos/qvel slice: a bare number for single-slot joints,
    a comma-separated list for multi-slot joints (e.g. free joints)."""
    values = [float(v) for v in values]
    if len(values) == 1:
        return values[0]
    return ", ".join(f"{v: .3f}" for v in values)

def check_joint_state(name, model, data):
    model = mujoco.MjModel.from_xml_path(MODEL_PATH)
    data = mujoco.MjData(model)
    joint_to_actuators = build_actuator_index(model)
    joint_names = search_joint_names(model)
    joint_state = {}
   
    if name in joint_names:
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        joint_type = int(model.jnt_type[joint_id])
        label, n_qpos, n_dof = JOINT_TYPE_INFO.get(int(joint_type), ("unknown", 0, 0))
        qpos_addr = model.jnt_qposadr[joint_id]
        qdof_addr = model.jnt_dofadr[joint_id]

        qpos_slice = data.qpos[qpos_addr : qpos_addr + n_qpos]
        qvel_slice = data.qvel[qdof_addr : qdof_addr + n_dof]

        current_qpos = format_slice(qpos_slice)
        current_qvel = format_slice(qvel_slice)

        drivers = ", ".join(joint_to_actuators.get(joint_id, ["None"]))
        joint_state["Name"] = name
        joint_state["Joint type"] = JOINT_TYPE_INFO[joint_type]
        joint_state["Position"] = current_qpos
        joint_state["Velocity"] = current_qvel
        joint_state["Drivers"] = drivers
    else:
        raise ValueError(f"no such a joint with name: {name}!")
    return joint_state

def check_joint_limits(name, model, data):
    joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    joint_type = model.jnt_type[joint_id]

    if joint_type == mujoco.mjtJoint.mjJNT_FREE:
        joint_range_str = "N/A (free joint)"
    elif model.jnt_limited[joint_id]:
        lo, hi = model.jnt_range[joint_id]
        # assert compare_two_numbers_values(lo, hi), f"Joint '{joint_name}' has invalid range: {lo} >= {hi}"
        if lo >= hi:
            raise ValueError(f"Warning: Joint '{joint_name}' has invalid range: {lo} >= {hi}.")
        joint_range_str = f"{lo: .3f}, {hi: .3f}"
        # Reject an accidental full rotation -- usually means degrees
        # were typed where radians were expected (see compiler angle).
        # assert (hi - lo) <= math.pi, (
        #     f"'{joint_name}' range spans more than a full turn: "
        #     f"{lo:.3f} to {hi:.3f} -- check units"
        # )
        if (hi - lo) > math.pi:
            raise ValueError(f"Warning: '{joint_name}' range spans more than a full turn: {lo:.3f} to {hi:.3f} -- check units.")
    else:
        joint_range_str = "N/A (unlimited)"

    return joint_range_str