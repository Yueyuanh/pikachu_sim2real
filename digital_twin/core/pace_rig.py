"""MuJoCo implementation of the exact BaseRigInterface used by the physical robot.

The torso and unselected joints are rigidly fixed by the experiment fixture.
Real collection must reproduce that fixture. No USB/CAN device is opened here.
"""
from __future__ import annotations

from collections import deque
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT / "02-real2sim-pace") not in sys.path:
    sys.path.insert(0, str(ROOT / "02-real2sim-pace"))

from common.hardware_io import BaseRigInterface
from common.kinematics_map import robot_to_motor
from common.safety_guard import MotorFeedback


def build_pace_model(cfg, joints, physics_dt=0.001):
    xml = Path(cfg.pace_cfg["mjlab"]["repo_path"]) / cfg.pace_cfg["mjlab"]["v038_xml_rel"]
    root = ET.fromstring(xml.read_text())
    meshdir = Path(root.find("compiler").get("meshdir", "."))
    root.find("compiler").set("meshdir", str((xml.parent / meshdir).resolve()))
    for tag in ("keyframe", "actuator", "equality"):
        for el in root.findall(tag):
            root.remove(el)
    option = root.find("option")
    if option is None:
        option = ET.SubElement(root, "option")
    option.set("timestep", str(physics_dt))
    option.set("integrator", "implicitfast")
    option.set("gravity", "0 0 -9.81")
    selected = {j.mjcf_name for j in joints}
    for body in root.iter("body"):
        for el in list(body.findall("freejoint")):
            body.remove(el)
        for el in list(body.findall("joint")):
            name = el.get("name")
            if name not in selected:
                # V038 hinges have zero local position. Bake the fixture angle
                # into the body transform before removing the passive DOF.
                if not np.allclose(np.fromstring(el.get("pos", "0 0 0"), sep=" "), 0):
                    raise ValueError(f"非零关节锚点需显式建模：{name}")
                q = cfg.by_mjcf[name].chirp_center_rad
                axis = np.fromstring(el.get("axis", "0 0 1"), sep=" ")
                rot = np.r_[math.cos(q / 2), axis / np.linalg.norm(axis) * math.sin(q / 2)]
                original = np.fromstring(body.get("quat", "1 0 0 0"), sep=" ")
                product = np.zeros(4)
                mujoco.mju_mulQuat(product, original, rot)
                body.set("quat", " ".join(map(str, product)))
                body.remove(el)
    for geom in root.iter("geom"):
        geom.set("contype", "0")
        geom.set("conaffinity", "0")
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    for j in joints:
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j.mjcf_name)
        dof = model.jnt_dofadr[jid]
        a = cfg.nominal_actuators[j.actuator]
        model.dof_armature[dof] = a["bench_nominal"]["rotor_inertia_kgm2"] * a["electrical"]["gear_ratio"] ** 2
        model.dof_damping[dof] = 0.04
        model.dof_frictionloss[dof] = 0.04
    return model


class MujocoPaceRig(BaseRigInterface):
    """MIT PD in robot radians: kp*(q_des-(q-bias))+kd*(dq_des-dq)+tau_ff.

    Returned feedback describes the beginning of this control interval; the
    submitted command advances the next interval. Delay is an integer number
    of control intervals, with PACE's nonnegative truncation convention.
    """
    backend_name = "mujoco_twin"

    def __init__(self, cfg, joints, *, dt=0.005, physics_dt=0.001, parameters=None):
        super().__init__(joints)
        self.cfg, self.dt = cfg, float(dt)
        self.substeps = round(self.dt / physics_dt)
        if self.substeps < 1 or not math.isclose(self.substeps * physics_dt, self.dt, abs_tol=1e-10):
            raise ValueError("控制周期必须是物理步长的整数倍")
        self.model = build_pace_model(cfg, joints, physics_dt)
        self.data = mujoco.MjData(self.model)
        ids = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, j.mjcf_name) for j in joints]
        self.qadr = self.model.jnt_qposadr[ids]
        self.vadr = self.model.jnt_dofadr[ids]
        self.bias = np.zeros(len(joints))
        self.delay_steps = 0
        self.enabled = set()
        self.last_torque = np.zeros(len(joints))
        self.commands = {}
        self.queue = deque()
        if parameters is not None:
            self.set_parameters(parameters)
        self.reset()

    def set_parameters(self, p):
        for key, field in (("armature", "dof_armature"), ("damping", "dof_damping"), ("friction", "dof_frictionloss")):
            values = np.asarray(p[key], dtype=float)
            if values.shape != self.bias.shape or not np.isfinite(values).all() or np.any(values < 0):
                raise ValueError(f"无效物理参数 {key}")
            getattr(self.model, field)[self.vadr] = values
        bias = np.asarray(p["bias"], dtype=float)
        if bias.shape != self.bias.shape or not np.isfinite(bias).all():
            raise ValueError("无效 bias")
        self.bias[:] = bias
        delay = float(p.get("delay_steps", 0))
        if not math.isfinite(delay) or not 0 <= delay <= 100:
            raise ValueError("无效 delay_steps")
        self.delay_steps = int(delay)

    def reset(self, q=None, dq=None, initial_commands=None):
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self.qadr] = (np.array([j.chirp_center_rad for j in self.joints]) if q is None else q) + self.bias
        self.data.qvel[self.vadr] = 0 if dq is None else dq
        self.last_torque[:] = 0
        self.commands = dict(initial_commands or {})
        self.queue.clear()
        for _ in range(self.delay_steps):
            self.queue.append(dict(self.commands))
        mujoco.mj_forward(self.model, self.data)

    def open(self):
        self._is_open = True

    def close(self):
        self.enabled.clear()
        self._is_open = False

    def switch_mit_mode(self, joint_names=None):
        return {name: True for name in (joint_names or self.by_name)}

    def enable_joints(self, joint_names=None):
        self.enabled.update(joint_names or self.by_name)

    def disable_all(self, repeats=3):
        self.enabled.clear()
        self.queue.clear()
        self.commands.clear()
        return self.refresh_all()

    def clear_faults(self, joint_names=None):
        pass

    def set_zero_position(self, joint_name):
        raise RuntimeError("数字孪生辨识接口不写入标定零点")

    def read_registers(self, joint_name):
        lim = self.by_name[joint_name].mit_limits
        return {"CTRL_MODE": 1, "PMAX": lim.p_max, "VMAX": lim.v_max, "TMAX": lim.t_max, "TIMEOUT": 0}

    def refresh_all(self, wait_ms=0):
        result = {}
        for i, j in enumerate(self.joints):
            q = float(self.data.qpos[self.qadr[i]] - self.bias[i])
            dq, tau = float(self.data.qvel[self.vadr[i]]), float(self.last_torque[i])
            qm, dqm, taum = robot_to_motor(q, dq, tau, j.calibration)
            result[j.name] = MotorFeedback(j.name, qm, dqm, taum, q, dq, tau, 1 if j.name in self.enabled else 0, 28., 26., 0., True)
        return result

    def send_mit_robot(self, commands, *, wait_ms=0):
        self.validate_commands(commands)
        feedback = self.refresh_all()
        self.commands.update(commands)
        self.queue.append(dict(self.commands))
        applied = self.queue.popleft() if len(self.queue) > self.delay_steps else {}
        for _ in range(self.substeps):
            self.data.qfrc_applied[:] = 0
            for i, j in enumerate(self.joints):
                if j.name in self.enabled and j.name in applied:
                    kp, kd, target, vel, ff = applied[j.name]
                    q = self.data.qpos[self.qadr[i]] - self.bias[i]
                    tau = kp * (target - q) + kd * (vel - self.data.qvel[self.vadr[i]]) + ff
                    tau = np.clip(tau, -j.mit_limits.t_max, j.mit_limits.t_max)
                    self.data.qfrc_applied[self.vadr[i]] = tau
                    self.last_torque[i] = tau
            mujoco.mj_step(self.model, self.data)
        return feedback
