"""SIM_ONLY H3D 2250. Use the original replay controller on the live FSM model."""
import hashlib
import importlib.util
import json
from pathlib import Path

import numpy as np
import yaml


H3D = "h3d_2250"
POLICY_ID = "H3-SIM-r01-h3d-2250-f160-shared-r1"
BUNDLE = Path(__file__).resolve().parent / "models" / H3D
SHA = {
    "contract.json": "242d17a05a3bddc4ef920a08c9dae579ff4fc7431c8b85160b2d04e29f9e9806",
    "controller.py": "fc2321097592844c551fdf9cf588e56be35bf3e8e3db7faff010394fbe4b9d14",
    "params/deploy.yaml": "111135118fdc078ca6ec8bdcc39be12c054739cbfa76b1856525b4dea5c62bdb",
    "exported/policy.onnx": "86072186e56beaeb964f182f3492f741b4ddad2e09608400c17f4a53272234d0",
}


class _JointNames:
    """Translate names only during Controller construction. All arrays are shared."""
    def __init__(self, model):
        self.model = model

    def __getattr__(self, key):
        return getattr(self.model, key)

    def joint(self, name):
        if name == "floating_base_joint":
            return self.model.joint("root")
        return self.model.joint(name.removesuffix("_joint").replace("_wheel", "_foot"))


class H3DPilot:
    def __init__(self, sim, folder=BUNDLE):
        self.sim, self.saved = sim, None
        for name, digest in SHA.items():
            if hashlib.sha256((folder / name).read_bytes()).hexdigest() != digest:
                raise RuntimeError(f"H3D SHA mismatch: {name}")
        flags = json.loads((folder / "contract.json").read_bytes())["actual_runtime_flags"]
        if (yaml.safe_load((folder / "params/deploy.yaml").read_bytes()) != flags
                or flags["state_sign"] != [1]*16 or flags["target_sign"] != [1]*16
                or not flags["sim_only"] or flags["hardware_enabled"]):
            raise ValueError("H3D training contract mismatch")
        spec = importlib.util.spec_from_file_location("h3d_replay", folder / "controller.py")
        replay = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(replay)
        m = sim.model
        view = _JointNames(m)
        joints = np.array([view.joint(name).id for name in replay.JOINTS])
        if (m.nu != 16 or m.opt.timestep != .005 or
                sorted(m.actuator_trnid[:, 0]) != sorted(joints)):
            raise ValueError("H3D requires the shared 16-axis, 5 ms AS2-W model")
        self.act = np.array([np.flatnonzero(m.actuator_trnid[:, 0] == j)[0] for j in joints])
        self.kp = np.array(flags["stiffness"])[flags["joint_ids_map"]]
        self.kd = np.array(flags["damping"])[flags["joint_ids_map"]]
        self.limits = m.jnt_actfrcrange[joints].copy()
        # The original controller checks effort limits, gains and order independently.
        try:
            self.activate()
            self.ctl = replay.Controller(folder, view, policy_dir=folder, sampling="replay45")
            self.ctl.model = m
            if (self.ctl.wheel_mode != "motor" or self.ctl.substeps != 4
                    or self.ctl.policy_sha256 != SHA["exported/policy.onnx"]):
                raise ValueError("H3D expected explicit wheel torque and 50 Hz policy")
        finally:
            self.release()

    def activate(self):
        if self.saved is not None:
            return
        m, ids = self.sim.model, self.act
        self.saved = {k: getattr(m, k).copy() for k in (
            "actuator_ctrllimited", "actuator_forcelimited", "actuator_forcerange",
            "actuator_gainprm", "actuator_biasprm")}
        m.actuator_ctrllimited[:] = False
        m.actuator_forcelimited[:] = True
        m.actuator_forcerange[ids] = self.limits
        m.actuator_gainprm[ids[:12], 0] = self.kp[:12]
        m.actuator_biasprm[ids[:12], 1] = -self.kp[:12]
        m.actuator_biasprm[ids[:12], 2] = -self.kd[:12]
        # Unit motor gain. Controller._explicit_wheels handles kd and brake every 5 ms.
        m.actuator_gainprm[ids[12:], 0] = 1.
        m.actuator_biasprm[ids[12:], :3] = 0.

    def release(self):
        if self.saved is not None:
            for name, values in self.saved.items():
                getattr(self.sim.model, name)[:] = values
            self.saved = None

    def reset(self):
        self.ctl.reset(self.sim.data)

    def step(self, cmd):
        if self.saved is None:
            raise RuntimeError("H3D actuators inactive")
        self.ctl.step(self.sim.data, cmd)
        return tuple(map(float, self.ctl.command))
