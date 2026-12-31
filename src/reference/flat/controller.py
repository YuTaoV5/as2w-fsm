"""One AS2-W blind_v3 ONNX policy driving a native MuJoCo simulation at 50 Hz.

The caller constructs the scene and sets the initial pose. See CONTROLLER.md
for the policy order, sampling convention and required actuator model.
"""

from __future__ import annotations

import hashlib
import math
from pathlib import Path
from typing import Sequence

import mujoco
import numpy as np
import onnxruntime as ort
import yaml


POLICY_DIR = Path("deploy/robots/as2w/config/policy/velocity/blind_v3")
LEGS = ("FL", "FR", "RL", "RR")
JOINTS = tuple(f"{leg}_{j}_joint" for leg in LEGS for j in ("hip", "thigh", "calf")) + tuple(
    f"{leg}_wheel_joint" for leg in LEGS
)
OBS_DIMS = {
    "base_ang_vel": 3,
    "projected_gravity": 3,
    "velocity_commands": 3,
    "joint_pos_rel": 12,
    "joint_vel_rel": 16,
    "last_action": 16,
    "heading_error": 1,
    "gait_phase": 2,
}


class Controller:
    """Stateful CPU evaluator. Use one instance per independently simulated robot."""

    def __init__(
        self, repo: Path, model: mujoco.MjModel, *,
        policy_dir: Path | None = None, sampling: str | None = None,
    ):
        folder = Path(repo) / POLICY_DIR if policy_dir is None else Path(policy_dir)
        self.model = model
        cfg = yaml.safe_load((folder / "params/deploy.yaml").read_text(encoding="utf-8"))
        self.dt = float(cfg["step_dt"])
        self.substeps = round(self.dt / model.opt.timestep)
        if self.dt != 0.02 or not math.isclose(self.substeps * model.opt.timestep, self.dt):
            raise ValueError("Expected a 50 Hz policy with an integral number of physics steps")

        obs = cfg["observations"]
        if tuple(obs) != tuple(OBS_DIMS) or any(
            obs[k]["history_length"] != 10 or obs[k]["scale"] != [1.0] * n or obs[k]["clip"] is not None
            for k, n in OBS_DIMS.items()
        ):
            raise ValueError("Expected the blind_v3 observation layout (10 frames per term)")
        if obs["joint_pos_rel"]["params"]["asset_cfg"]["joint_ids"] != list(range(12)):
            raise ValueError("Only leg positions belong in the blind_v3 observations")
        self.max_error = obs["heading_error"]["params"]["max_error"]
        self.gait = obs["gait_phase"]["params"]
        self.march_supported = cfg.get("gait_march", False)

        legs = cfg["actions"]["JointPositionAction"]
        self.brake = wheels = cfg["actions"]["JointVelocityAction"]
        if (tuple(legs["joint_names"] + wheels["joint_names"]) != JOINTS
                or legs["joint_ids"] + wheels["joint_ids"] != list(range(16))):
            raise ValueError("Expected 12 leg angles followed by 4 wheel speeds in FL/FR/RL/RR order")
        self._bind_model(cfg)
        self.sampling = sampling if sampling is not None else (
            "tinynav" if self.wheel_mode == "velocity" else "replay45"
        )
        if self.sampling not in ("tinynav", "replay45"):
            raise ValueError("sampling must be 'tinynav' or 'replay45'")
        if self.sampling == "tinynav":
            gyro = int(model.sensor("imu_ang_vel").adr[0])
            self._gyro_slice = slice(gyro, gyro + 3)
        # The published CPU replay subtracts the double precision MJCF stance
        # before converting the frame to float32. tinynav uses a float32 stance.
        target_type = np.float32 if self.sampling == "tinynav" else np.float64
        cmd = cfg["commands"]["base_velocity"]
        self.deadzone = target_type(cmd["zero_threshold"])
        self.cmd_bounds = np.array(
            [cmd["ranges"][k] for k in ("lin_vel_x", "lin_vel_y", "ang_vel_z")], target_type
        ).T
        self.default = np.array(cfg["default_joint_pos"], target_type)
        self.scale = np.array(legs["scale"] + wheels["scale"], np.float32)
        self.offset = np.array(legs["offset"] + wheels["offset"], target_type)
        assert legs["clip"] is None and wheels["clip"] is None and cfg["sim_only"]

        # Each term owns its own oldest-to-newest slice of the ONNX input.
        self.observation = np.zeros((1, 560), np.float32)
        self.history = {}
        start = 0
        for name, width in OBS_DIMS.items():
            end = start + 10 * width
            self.history[name] = self.observation[0, start:end].reshape(10, width)
            start = end

        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        raw = (folder / "exported/policy.onnx").read_bytes()
        self.policy_sha256 = hashlib.sha256(raw).hexdigest()
        self.session = ort.InferenceSession(raw, options, providers=["CPUExecutionProvider"])
        for items, name, width in ((self.session.get_inputs(), "obs", 560),
                                   (self.session.get_outputs(), "actions", 16)):
            if (len(items) != 1 or items[0].name != name or items[0].shape != [1, width]
                    or items[0].type != "tensor(float)"):
                raise ValueError(f"Expected ONNX tensor {name} of shape [1, {width}] and type float32")
        self._data = None

    def _bind_model(self, cfg: dict) -> None:
        m = self.model
        self.root = int(m.joint("floating_base_joint").qposadr[0])
        self.root_dof = int(m.joint("floating_base_joint").dofadr[0])
        ids = np.array([m.joint(name).id for name in JOINTS])
        self.qadr, self.dadr = m.jnt_qposadr[ids], m.jnt_dofadr[ids]
        # MJCF, policy and SDK orders differ. Bind by the joint actually driven.
        if (m.nu not in (12, 16) or not np.all(m.actuator_trntype == mujoco.mjtTrn.mjTRN_JOINT)
                or set(m.actuator_trnid[:, 0]) != set(ids[:m.nu])):
            raise ValueError("Expected 12 leg servos and optionally 4 wheel actuators")
        self.act = np.array([np.flatnonzero(m.actuator_trnid[:, 0] == j)[0] for j in ids[:m.nu]])
        # export_deploy_yaml writes kp and kd in SDK order, in contrast to the offsets.
        kp = np.array(cfg["stiffness"])[cfg["joint_ids_map"]]
        kd = np.array(cfg["damping"])[cfg["joint_ids_map"]]
        self.wheel_kd = kd[12:].copy()
        force = np.array([60, 60, 90] * 4 + [15] * 4)[:m.nu]
        self.wheel_mode = "explicit" if m.nu == 12 else "velocity"
        if m.nu == 16 and np.all(m.actuator_biasprm[self.act[12:], 2] == 0):
            self.wheel_mode = "motor"
            kd[12:] = 0
        if not (np.allclose(m.actuator_gainprm[self.act, 0], np.r_[kp[:12], self.wheel_kd][:m.nu])
                and np.allclose(m.actuator_biasprm[self.act, :3], np.c_[np.zeros(16), -kp, -kd][:m.nu])
                and np.all(m.actuator_forcelimited) and not np.any(m.actuator_ctrllimited)
                and np.allclose(m.actuator_forcerange[self.act], np.c_[-force, force])):
            raise ValueError("AS2-W PD gains, control limits or effort limits do not match blind_v3")

    def reset(self, data: mujoco.MjData) -> None:
        """Reset policy state around the caller's pose and velocities, without stepping."""
        self._data = data
        self.ticks = 0
        self.heading_target = self.phase = 0.0
        self.idle_ticks = 0
        self.braked = self.march = False
        self.hold = np.zeros(4)
        self.last_action = np.zeros(16, np.float32)
        self.command = np.zeros(3, np.float32)
        self.observation.fill(0)
        data.ctrl[self.act] = self.default[:self.model.nu]
        if self.wheel_mode == "explicit":
            data.qfrc_applied[self.dadr[12:]] = 0
        mujoco.mj_forward(self.model, data)
        if self.sampling == "tinynav":
            self._gyro = data.sensordata[self._gyro_slice].copy()

    def _heading(self, yaw: float) -> float:
        if self.ticks == 0 or (self.ticks == 1 and self.sampling == "tinynav"):
            self.heading_target = yaw
        else:
            self.heading_target += float(self.command[2]) * self.dt
        delta = self.heading_target - yaw
        wrapped = (math.atan2(math.sin(delta), math.cos(delta)) if self.sampling == "tinynav"
                   else (delta + math.pi) % math.tau - math.pi)
        error = max(-self.max_error, min(self.max_error, wrapped))
        self.heading_target = yaw + error
        return error

    def _clock(self) -> tuple[float, float]:
        vx, vy, wz = map(float, self.command)
        g = self.gait
        if self.ticks:
            speed = max(math.hypot(vx - wz*y, vy + wz*x) for x, y in g["foot_xy"])
            rate = max(1.0, speed / g["ref_speed"]) / g["period"]
            self.phase = (self.phase + self.dt * rate) % 1.0
        drivable = (abs(vy) <= float(np.float32(g["drivable_max_lin_vel_y"]))
                    and abs(wz) <= float(np.float32(g["drivable_max_ang_vel_z"])))
        if drivable and not (self.march and self.march_supported):
            return 0.0, 0.0
        angle = math.tau * self.phase
        return math.sin(angle), math.cos(angle)

    def _observe(self, data: mujoco.MjData, cmd: Sequence[float]) -> None:
        command = np.asarray(cmd, dtype=self.cmd_bounds.dtype)
        if command.shape != (3,) or not np.isfinite(command).all():
            raise ValueError("Expected finite physical command (vx, vy, wz)")
        self.command = np.clip(command, *self.cmd_bounds)
        if np.linalg.norm(self.command) <= self.deadzone:
            self.command.fill(0)

        quat = data.qpos[self.root+3:self.root+7]
        rot = np.empty(9)
        mujoco.mju_quat2Mat(rot, quat)
        if self.sampling == "tinynav":
            w, x, y, z = quat
            yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
            gyro = self._gyro
        else:
            yaw = math.atan2(rot[3], rot[0])
            gyro = data.qvel[self.root_dof+3:self.root_dof+6]
        values = (
            gyro, -rot[6:9], self.command,
            data.qpos[self.qadr[:12]].astype(self.default.dtype) - self.default[:12],
            data.qvel[self.dadr], self.last_action, self._heading(yaw), self._clock(),
        )
        for buf, value in zip(self.history.values(), values, strict=True):
            if self.ticks:
                buf[:-1] = buf[1:]
                buf[-1] = value
            else:
                buf[:] = value
        if not np.isfinite(self.observation).all():
            raise FloatingPointError("Non-finite blind_v3 observation")

    def _targets(self, data: mujoco.MjData, action: np.ndarray) -> None:
        target = self.offset + self.scale * action
        b = self.brake
        idle = abs(self.command[0]) <= np.float32(b["brake_max_forward"])
        self.idle_ticks = self.idle_ticks + 1 if idle else 0
        wide = self.braked or self.idle_ticks * self.dt >= b["brake_after_s"] - 0.5 * self.dt
        limit = b["brake_below_speed"] * (b["brake_release_ratio"] if wide else 1.0)
        engage = bool(idle and b["zero_when_command_zero"]
                      and np.all(np.abs(data.qvel[self.dadr[12:]]) < limit))
        if engage:
            target[12:] = 0.0
            if not self.braked:
                self.hold[:] = data.qpos[self.qadr[12:]]
        self.braked = engage
        data.ctrl[self.act[:12]] = target[:12]
        self.wheel_target = target[12:]
        if self.wheel_mode == "velocity":
            data.ctrl[self.act[12:]] = self.wheel_target

    def _explicit_wheels(self, data: mujoco.MjData) -> None:
        dofs = self.dadr[12:]
        tau = self.wheel_kd * (self.wheel_target - data.qvel[dofs])
        if self.braked:
            error = self.hold - data.qpos[self.qadr[12:]]
            tau += self.brake["brake_hold_kp"] * ((error + math.pi) % math.tau - math.pi)
        tau = np.clip(tau, -15.0, 15.0)
        if self.wheel_mode == "explicit":
            data.qfrc_applied[dofs] = tau
        else:
            data.ctrl[self.act[12:]] = tau

    def step(self, data: mujoco.MjData, cmd: Sequence[float]) -> np.ndarray:
        """Apply a body-frame (m/s, m/s, rad/s) command for 20 ms. Return raw actions."""
        if self._data is not data:
            raise RuntimeError("Call reset(data) before starting a simulation")
        self._observe(data, cmd)
        action = self.session.run(["actions"], {"obs": self.observation})[0][0]
        if not np.isfinite(action).all():
            raise FloatingPointError("Non-finite blind_v3 action")
        self._targets(data, action)
        for _ in range(self.substeps):
            if self.wheel_mode != "velocity":
                self._explicit_wheels(data)
            elif self.braked:
                # Velocity servo torque = kd*(ctrl-dq). Refresh angle hold every substep.
                error = self.hold - data.qpos[self.qadr[12:]]
                data.ctrl[self.act[12:]] = self.brake["brake_hold_kp"] * error / self.wheel_kd
            mujoco.mj_step(self.model, data)
        if not (np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()):
            raise FloatingPointError("Non-finite MuJoCo state")
        # tinynav-sim reads the gyro from the last mj_step. Preserve that sample
        # before refreshing geometry/contact fields for the external evaluator.
        if self.sampling == "tinynav":
            self._gyro[:] = data.sensordata[self._gyro_slice]
        mujoco.mj_forward(self.model, data)
        self.last_action[:] = action
        self.ticks += 1
        return action
