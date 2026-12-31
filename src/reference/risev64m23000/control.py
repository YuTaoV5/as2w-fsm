"""Simulator-independent policy/action and actuator contract from the mjlab run."""
from pathlib import Path
import xml.etree.ElementTree as ET

import torch

from as2w_sim.robot import JOINT_NAMES, ROOT

START_HEIGHT = 0.42553954546378975 - 0.0021
RESET_LEGS = (0.0, 0.65, -1.3) * 4
SUPPORT_BIAS = (
    0.187595397233963, 0.6661548614501953, -1.13314688205719,
    -0.186934694647789, 0.6661549210548401, -1.133676528930664,
    0.16516348719596863, 0.6643236875534058, -1.1530039310455322,
    -0.16450278460979462, 0.6643238663673401, -1.153533697128296,
)
EFFORT_LIMITS = (60., 60., 90.) * 4 + (15.,) * 4
SPEED_LIMITS = (25., 25., 16.67) * 4 + (98.47,) * 4
FRONT_WHEEL_ACTIONS = slice(12, 14)  # FR_foot, FL_foot in JOINT_NAMES


# Mode2 V6.4 inherits the uniform V6.1 low-PD gains.
LOW_PD_KP = (25.,) * 12
LOW_PD_KD = (.8,) * 12
LOW_PD_WHEEL_KD = .5


def low_pd_gains(device):
    return dict(leg_kp=torch.tensor(LOW_PD_KP, device=device),
                leg_kd=torch.tensor(LOW_PD_KD, device=device), wheel_kd=LOW_PD_WHEEL_KD)


def targets(actions: torch.Tensor) -> torch.Tensor:
    """Raw clipped policy actions to 12 leg positions and 4 wheel speeds."""
    if actions.shape[-1] != 16:
        raise ValueError("Expected sixteen actions")
    return torch.cat((actions[..., :12] * 0.25 + actions.new_tensor(SUPPORT_BIAS),
                      (actions[..., 12:] * 5.0).clamp(-98.47, 98.47)), dim=-1)


def torques(q: torch.Tensor, dq: torch.Tensor, target: torch.Tensor, *,
            kp_scale: float | torch.Tensor = 1., kd_scale: float | torch.Tensor = 1.,
            leg_kp: float | torch.Tensor = 25., leg_kd: float | torch.Tensor = .8,
            wheel_kd: float = .5) -> torch.Tensor:
    """Explicit 2 ms PD, effort clamp and outward-only motor speed guard."""
    if q.shape != dq.shape or q.shape != target.shape or q.shape[-1] != 16:
        raise ValueError("Joint tensors must all be [..., 16]")
    command = torch.cat((leg_kp * kp_scale * (target[..., :12] - q[..., :12]) - leg_kd * kd_scale * dq[..., :12],
                         wheel_kd * (target[..., 12:] - dq[..., 12:])), dim=-1)
    effort_limit = q.new_tensor(EFFORT_LIMITS)
    speed_limit = q.new_tensor(SPEED_LIMITS)
    effort = command.clamp(-effort_limit, effort_limit)
    return effort.masked_fill((dq.abs() >= speed_limit) & (dq * effort > 0), 0.0)


def observation(ang_vel, gravity, command, q, dq, action):
    """Clean actor input; no episode clock, state machine or history."""
    reset = q.new_tensor(RESET_LEGS)
    return torch.cat((ang_vel * 0.25, gravity,
                      command * q.new_tensor([2.0, 2.0, 0.25]),
                      q[..., :12] - reset, dq * 0.05, action), dim=-1)


def prepare_isaac_urdf(directory: Path) -> Path:
    """Make a local derived URDF; never modify the shared project or source URDF."""
    directory = Path(directory).resolve()
    directory.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(ROOT / "assets/as2w/as2w_isaac.urdf")
    mesh_dir = ROOT / "assets/as2w/source/meshes"
    for mesh in tree.findall(".//mesh"):
        mesh_path = mesh_dir / Path(mesh.attrib["filename"]).name
        if not mesh_path.is_file():
            raise FileNotFoundError(mesh_path)
        mesh.set("filename", str(mesh_path))
    result = directory / "as2w_isaac.urdf"
    tree.write(result, encoding="unicode")
    return result


def validate_urdf_limits():
    """Refuse silent drift from the source robot's effort or speed limits."""
    root = ET.parse(ROOT / "assets/as2w/source/as2w.urdf").getroot()
    joints = {j.get("name"): j for j in root.findall("joint")}
    for name, effort, speed in zip(JOINT_NAMES, EFFORT_LIMITS, SPEED_LIMITS):
        limit = joints[name].find("limit")
        if float(limit.get("effort")) != effort or float(limit.get("velocity")) != speed:
            raise ValueError(f"URDF motor limits changed for {name}")
