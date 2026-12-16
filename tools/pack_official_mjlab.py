#!/usr/bin/env python3
"""Build the official mjlab (AnyMotion as2w) config package + reproducible archive.

Outputs (relative to repo root):
  official_mjlab/robot_as2w_official.xml   official robot-only MJCF (robot/* + official
                                            options/actuators/excludes/keyframe, no terrain)
  official_mjlab/official_mjlab.json       machine-readable config snapshot
  official_mjlab/provenance.json           source / hashes / verification provenance
  official_mjlab/SHA256SUMS                key-asset manifest (repo-relative paths)
  dist/as2w-official-mjlab-20261216.tar.gz self-contained archive (+ .sha256)

Run:  python tools/pack_official_mjlab.py [--no-archive]
"""
from __future__ import annotations

import argparse
import gzip
import hashlib
import json
import tarfile
import time
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ANY = ROOT / "assets" / "anymotion"
FLAT = ROOT / "flat"
OUT = ROOT / "official_mjlab"
DIST = ROOT / "dist"
DATE = "2026-12-16"
TAG = "20261216"
PKG = f"as2w-official-mjlab-{TAG}"
ARCHIVE = DIST / f"{PKG}.tar.gz"

ANYMOTION_COMMIT = "5c5a24ddf89998cc13be3d249146c6f9efbb98b3"
POLICY_SHA = "6dd593acf9028d9e390d266f5d801d7cc5ccddc3a5dd65d886efa930fe4390a5"
BESTPT_SHA = "54b1a48d4c0f4cfd089890fe2c9403bfd0ee779cfdb29e308d4782b9d64f09e1"
BASELINE_COMMIT = "fe16cae"
PAD_CANDIDATES = [[6.0, -8.0], [4.6, -7.2], [6.6, -5.8], [3.6, -8.8], [7.2, -9.0], [-6.6, -8.4]]
PAD_MIN_DIST = 2.2
PARK_XY = [40.0, 0.0]


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def find_body(root, name):
    for b in root.find("worldbody").iter("body"):
        if b.get("name") == name:
            return b
    raise KeyError(name)


def desc(b):
    out = [b]
    for c in b.findall("body"):
        out += desc(c)
    return out


def build_robot_only_xml():
    """Extract the official robot subtree into a standalone MJCF (no terrain)."""
    lines = (ANY / "scene.xml").read_text(encoding="utf-8").splitlines()
    r0 = next(i for i, l in enumerate(lines) if '<body name="robot/base_link"' in l)
    depth, r1 = 0, None
    for i in range(r0, len(lines)):
        depth += lines[i].count("<body ") - lines[i].count("</body>")
        if depth == 0:
            r1 = i
            break
    robot = lines[r0:r1 + 1]
    meshes = [l for l in lines if '<mesh name="robot/' in l]
    a0 = next(i for i, l in enumerate(lines) if l.strip() == "<actuator>")
    a1 = next(i for i in range(a0, len(lines)) if lines[i].strip() == "</actuator>")
    acts = [l for l in lines[a0 + 1:a1] if l.strip()]
    excl = [l for l in lines if "<exclude " in l]
    k0 = next(i for i, l in enumerate(lines) if l.strip() == "<keyframe>")
    k1 = next(i for i in range(k0, len(lines)) if lines[i].strip() == "</keyframe>")
    keys = [l for l in lines[k0 + 1:k1] if l.strip()]
    lights = [l.replace(' type="directional"', '') for l in lines if l.strip().startswith("<light ")]
    assert len(meshes) == 18 and len(acts) == 16 and len(excl) == 8, (len(meshes), len(acts), len(excl))
    out = [
        '<mujoco model="as2w_official_mjlab">',
        '  <!-- Official AnyMotion as2w mjlab robot (robot/*) extracted verbatim from',
        '       assets/anymotion/scene.xml (AnyMotion v0.1.0 ' + ANYMOTION_COMMIT + ').',
        '       No terrain: drop this subtree into any world map (see flat/make_any_scene.py).',
        '       mujoco 3.2.3 compatibility: option ccd_iterations and light type="directional"',
        '       are omitted (the official robot uses primitive collision geoms only, so ccd',
        '       does not affect it). Full official scene: assets/anymotion/scene.xml. -->',
        '  <compiler angle="radian" meshdir="../flat/meshes" />',
        '  <option timestep="0.005" integrator="implicitfast" iterations="10" ls_iterations="20" />',
        "  <asset>",
        *meshes,
        "  </asset>",
        "  <worldbody>",
        *lights,
        "    <!-- robot/base_link pos matches official scene.xml (keyframe init_state overrides) -->",
        *robot,
        "  </worldbody>",
        "  <contact>",
        *excl,
        "  </contact>",
        "  <actuator>",
        *acts,
        "  </actuator>",
        "  <keyframe>",
        *keys,
        "  </keyframe>",
        "</mujoco>",
        "",
    ]
    return "\n".join(out)


def parse_config():
    spec = json.loads((ANY / "policy_spec.json").read_text(encoding="utf-8"))
    clips = json.loads((ANY / "clips.json").read_text(encoding="utf-8"))
    scene = ET.parse(ANY / "scene.xml").getroot()
    robot_root = find_body(scene, "robot/base_link")
    bodies = desc(robot_root)
    robot_bodies = []
    for b in bodies:
        i = b.find("inertial")
        if i is None or not i.get("mass"):
            continue
        robot_bodies.append(dict(
            name=b.get("name"), mass=float(i.get("mass")),
            com_inertial=[float(x) for x in i.get("pos").split()],
            inertial_quat=[float(x) for x in i.get("quat").split()] if i.get("quat") else None,
            diaginertia=[float(x) for x in i.get("diaginertia").split()],
        ))
    total_mass = round(sum(b["mass"] for b in robot_bodies), 3)

    joints, geoms_collide, geoms_visual = [], [], []
    for b in bodies:
        for j in b.findall("joint"):
            joints.append(dict(
                name=j.get("name"), type=j.get("type", "hinge"), axis=j.get("axis"),
                range=[float(x) for x in j.get("range").split()] if j.get("range") else None,
                armature=float(j.get("armature")) if j.get("armature") else 0.0,
                damping=float(j.get("damping")) if j.get("damping") else 0.0,
                frictionloss=float(j.get("frictionloss")) if j.get("frictionloss") else 0.0,
                body=b.get("name"),
            ))
        for g in b.findall("geom"):
            item = dict(
                name=g.get("name"), body=b.get("name"), type=g.get("type", "sphere"),
                size=g.get("size"), pos=g.get("pos"), quat=g.get("quat"),
                condim=int(g.get("condim", 3)),
                solref=[float(x) for x in g.get("solref").split()] if g.get("solref") else None,
                friction=[float(x) for x in g.get("friction").split()] if g.get("friction") else None,
                contype=int(g.get("contype", 1)), conaffinity=int(g.get("conaffinity", 1)),
                mesh=g.get("mesh"),
            )
            (geoms_visual if item["contype"] == 0 and item["conaffinity"] == 0 else geoms_collide).append(item)
    # order joints: free root first, then spec order
    joints_sorted = []
    rj = next(j for j in joints if j["name"] == "robot/root")
    joints_sorted.append(rj)
    for n in spec["joints"]["names"]:
        joints_sorted.append(next(j for j in joints if j["name"] == "robot/" + n))

    acts = []
    for a in scene.find("actuator"):
        nm = a.get("name")
        gain = [float(x) for x in a.get("gainprm", "0").split()]
        bias = [float(x) for x in a.get("biasprm", "0").split()]
        fr = [float(x) for x in a.get("forcerange").split()] if a.get("forcerange") else None
        kp = -bias[1] if len(bias) > 1 and bias[1] != 0 else 0.0
        kd = -bias[2] if len(bias) > 2 else 0.0
        acts.append(dict(
            name=nm, joint=a.get("joint"), biastype=a.get("biastype"),
            gainprm=gain, biasprm=bias, kp=kp, kd=kd,
            forcerange=fr,
            ctrlrange=[float(x) for x in a.get("ctrlrange").split()] if a.get("ctrlrange") else None,
            ctrllimited=a.get("ctrllimited", "true") == "true",
            forcelimited=a.get("forcelimited", "true") == "true",
            role="wheel_velocity_servo" if a.get("joint", "").endswith("_foot_joint") else "leg_position_pd",
        ))
    excludes = [dict(body1=e.get("body1"), body2=e.get("body2")) for e in scene.iter("exclude")]
    kf = next(scene.iter("key"))
    scene_opt = scene.find("option").attrib
    sim = spec["sim"]
    action = spec["action"]
    refs = sorted((ANY / "reference").glob("*.bin"))
    ref_sha = {p.stem: sha256(p) for p in refs}
    meshes = sorted((FLAT / "meshes").glob("*.STL"))
    mesh_sha = {p.name: sha256(p) for p in meshes}
    fam = {}
    for c in clips["clips"]:
        fam[c["family"]] = fam.get(c["family"], 0) + 1
    init_h = float(spec["init_height_m"])
    max_dz = min(0.10, 0.25 * init_h)
    max_xy = max(0.35, 0.75 * init_h)

    cfg = {
        "schema": "as2w-official-mjlab-config/v1",
        "generated_at": DATE,
        "package": {"name": PKG, "archive": f"dist/{PKG}.tar.gz",
                    "repo": "https://github.com/YuTaoV5/as2w-fsm", "baseline_commit": BASELINE_COMMIT},
        "source": {
            "project": "AnyMotion", "robot": "as2w", "tag": "v0.1.0", "commit": ANYMOTION_COMMIT,
            "release_assets": ["web/policy.onnx", "to_trajectories.tar.gz (104 reference npz -> reference/*.bin)",
                               "policy_spec.json / scene.mjb / scene.xml", "best.pt"],
            "policy_onnx_sha256": POLICY_SHA, "best_pt_sha256": BESTPT_SHA,
            "official_mujoco_version": spec.get("mujoco_version", "3.11.0"),
            "official_strict_success": spec.get("strict_success"),
            "note": "No official source code is redistributed here; the runtime contract is "
                    "re-implemented from the Release assets (policy.onnx, reference/*.bin, "
                    "policy_spec.json, scene.xml) in tools/anymotion_core.py and cross-checked "
                    "against the official CPU eval (eval/anymotion/official_*.json).",
        },
        "robot": {
            "model": "official mjlab AS2-W (names robot/*, base_link + JT128 + 4 legs)",
            "root_body": "robot/base_link", "root_joint": "robot/root",
            "total_mass_kg": total_mass,
            "bodies": robot_bodies,
            "joints": joints_sorted,
            "armature": {j["name"]: j["armature"] for j in joints_sorted if j["armature"]},
            "default_pose": {
                "default_q": action["default_q"],
                "init_state_qpos": [float(x) for x in kf.get("qpos").split()],
                "init_state_ctrl": [float(x) for x in kf.get("ctrl").split()],
                "init_state_note": "base z=0.358659; reference frame-0 root z ranges 0.349-0.56 depending on clip",
            },
            "collision": {
                "count": len(geoms_collide), "condim": 6, "solref": [0.01, 1.0],
                "geoms": geoms_collide,
                "contact_excludes": excludes,
                "self_collision": "ON except the 8 excludes above",
            },
            "visual": {"mesh_geoms": len(geoms_visual), "note": "contype=0/conaffinity=0"},
        },
        "environment": {
            "mujoco_version_official": spec.get("mujoco_version", "3.11.0"),
            "timestep": float(scene_opt.get("timestep", 0.005)),
            "integrator": scene_opt.get("integrator", "implicitfast"),
            "cone": sim.get("cone", "pyramidal"), "solver": sim.get("solver", "newton"),
            "iterations": int(scene_opt.get("iterations", 10)),
            "ls_iterations": int(scene_opt.get("ls_iterations", 20)),
            "tolerance": float(sim.get("tolerance", 1e-8)),
            "ccd_iterations": int(scene_opt.get("ccd_iterations", 50)),
            "gravity": [0.0, 0.0, -9.81],
            "terrain": {"geom": "terrain", "type": "plane",
                        "friction": [1.0, 0.005, 0.0001], "solref": [0.02, 1.0],
                        "solimp": [0.9, 0.95, 0.001, 0.5, 2.0], "condim": 3},
            "effective_robot_ground_contact": {
                "dim": 6, "friction": [1.0, 1.0, 0.005, 0.0001, 0.0001],
                "solref": [0.015, 1.0], "solimp": [0.9, 0.95, 0.001, 0.5, 2.0],
                "rules": {
                    "friction": "element-wise max(geom1, geom2) -> max(robot 1.0, terrain 1.0) = 1.0",
                    "solref": "solmix-weighted average (default solmix=1) -> avg(terrain 0.02, robot 0.01) = 0.015",
                    "condim": "max(terrain 3, robot 6) = 6",
                    "verified_on": "P3 venv mujoco 3.2.3: contact print for robot/FR_foot & robot/FR_calf on terrain",
                },
            },
        },
        "control": {
            "type": "official affine PD actuators + per-substep PMSM envelope clip",
            "actuators": acts,
            "legs": "ctrl = position target (q0 + alpha*a); tau = kp*(ctrl-q) - kd*qd, forcerange ±60/60/90",
            "wheels": "ctrl = velocity target (clip(alpha*a, ±98.47)); tau = kd*(ctrl - qd), kd=0.5, forcerange ±15",
            "pmsm": {
                "clip": bool(action.get("pmsm_clip", True)), "motor_knee": float(action.get("motor_knee", 0.70)),
                "tau_max": action["effort_limit"], "w_max": action["joint_velocity_limit"],
                "speed_limits_from": "action.joint_velocity_limit (hip 25, thigh 25, calf 16.67, wheel 98.47 rad/s)",
                "formula": "k_m=1-knee; w_r=qd/w_max; tau_lo/hi=tau_max*clip((±1-w_r)/k_m,-1,1); "
                           "u_lo/hi = q+(tau+kd*qd)/kp (legs) or qd+tau/kd (wheels); ctrl=clip(u_des,u_lo,u_hi)",
                "reference_impl": "tools/anymotion_core.py::_pmsm_clip_ctrl",
                "per": "each 5 ms physics substep (4 per 50 Hz control frame)",
            },
            "action": {
                "dim": 16, "default_q": action["default_q"], "action_scale": action["action_scale"],
                "velocity_joints": spec["joints"]["velocity_joints"],
                "velocity_limit": action["velocity_limit"], "joint_velocity_limit": action["joint_velocity_limit"],
                "legs": "q0 + alpha * a", "wheels": "clip(alpha * a, ±velocity_limit)",
            },
            "control_hz": 1.0 / float(spec["timing"]["control_dt"]),
            "physics_dt": float(spec["timing"]["physics_dt"]),
            "decimation": int(spec["timing"]["decimation"]),
        },
        "contract": {
            "observation": {
                "dim": 60, "history": int(spec["history"]["length"]), "history_shape": [1, 10, 60],
                "components": [
                    {"name": "q-q0", "dim": 16}, {"name": "dq", "dim": 16},
                    {"name": "base_ang_vel_b", "dim": 3}, {"name": "-R[2,:] (gravity)", "dim": 3},
                    {"name": "a_prev", "dim": 16}, {"name": "(R_ref^T R)[:, :2].reshape(6)", "dim": 6},
                ],
            },
            "goal": {"dim": int(spec["goal"]["dim"]), "frames": int(spec["goal"]["frames"]),
                     "q_offset_in_goal": int(spec["observation"].get("goal_q_offset", 15)),
                     "note": "goal = 470 dims: 10 frames x (root pos 3 + quat 4 + q 16 + ...)"},
            "policy_io": spec["onnx"],
            "reset": "official robot teleported to reference frame 0 (root pos/quat/vel + joint q/qd), warmstart zeroed",
            "termination": {"height_m": float(spec["termination"]["height_m"]),
                            "tilt": float(spec["termination"]["tilt"]),
                            "ori_rad": float(spec["termination"]["ori_rad"])},
            "init_height_m": init_h,
            "strict_success": {
                "text": spec.get("strict_success"),
                "drot_deg_lt": 30.0, "ori_end_deg_lt": 30.0,
                "z_max_m_lt": round(max_dz, 6), "xy_end_m_lt": round(max_xy, 6),
                "tracked_to_end": True, "never_failed": True,
                "formula": "max_dz=min(0.10, 0.25*init_height); max_xy=max(0.35, 0.75*init_height); "
                           "full = T>=L-1 and never_failed; strict = full and |drot|<30 and ori_end<30 and z_max<max_dz and xy_end<max_xy",
                "reference_impl": "tools/anymotion_core.py::clip_metrics",
            },
            "hold_s": 1.0,
            "note": "matched by tools/anymotion_run.py (standalone official scene) and the in-FSM player (as2w_fsm.py::AnyMotionWorld)",
        },
        "policy": {"file": "assets/anymotion/policy.onnx", "sha256": POLICY_SHA,
                   "opset": spec["onnx"].get("opset"), "inputs": spec["onnx"]["inputs"],
                   "outputs": spec["onnx"]["outputs"], "dtype": spec["onnx"].get("dtype")},
        "references": {
            "dir": "assets/anymotion/reference/", "count": len(refs),
            "row_size": int(spec["reference"]["row_size"]), "dtype": spec["reference"]["dtype"],
            "columns": spec["reference"]["columns"], "families": fam,
            "clips": clips["clips"], "sha256": ref_sha,
        },
        "world": {
            "world_map_model": "flat/as2w_scene.xml", "combined_model": "flat/as2w_scene_any.xml",
            "generators": ["flat/make_world.py", "flat/make_any_scene.py"],
            "mesh_dir": "flat/meshes", "mesh_count": len(meshes), "mesh_sha256": mesh_sha,
            "map": "14x12 m unified terrain map (lab 4-step stairs 17/15/15/13 cm + platform + 3 m ramp; "
                   "flights B/C; stone steps + ramp; gravel; 4 cones; sand/mud/water; obstacle strip; walls)",
            "any_motion_pad_default": PAD_CANDIDATES[0], "any_motion_pad_candidates": PAD_CANDIDATES,
            "any_motion_pad_min_distance_from_our_robot_m": PAD_MIN_DIST,
            "park_position": [PARK_XY[0], PARK_XY[1], 0.5],
            "note": "baseline (dual-contract) keeps our Y23 mesh robot + official robot/* in one model; "
                    "the unified target keeps THIS world map and uses the official robot only",
        },
        "fsm_baseline": {
            "repo_commit": BASELINE_COMMIT, "date": DATE,
            "model": "flat/as2w_scene_any.xml (world + our Y23 robot + official robot/*)",
            "fsm_robot": "our Y23 mesh-collision robot (18 STL geoms, condim 3, no armature, self-collision off)",
            "fsm_env": {"timestep": 0.00125, "integrator": "euler", "iterations": 100, "ls_iterations": 50,
                        "contact_solref": [0.007, 1.0], "ground_mu": 0.62},
            "fsm_control": {"actuators": "torque motors + software PD",
                            "flat_v449": {"kp_legs": 55.0, "kd_legs": 2.0, "wheel_kd": 1.0},
                            "factory_stand_getup": {"kp_legs": 200.0, "kd_legs": 4.0, "wheel_kd": 4.0 / 2.0}},
            "anymotion": "official robot/* + official env/PD/PMSM, played in-world (options/solref/contact-mask switched per clip)",
            "default_any_motion": "104/104 strict in a single FSM session; metrics within drot 0.0017 deg / ori 0.0046 deg / xy 0.3 mm of the standalone official scene",
            "decisions": "2026-12-16 user: unify globally to the official mjlab configuration (see unification_target)",
        },
        "unification_target": {
            "decision": "user 2026-12-16: 全局统一成官方 mjlab 配置",
            "status": "PRE-MIGRATION: package + docs ready; migration NOT started (per 'pack & document before doing')",
            "scope": [
                "robot model = official robot/* only (primitive collision condim 6, armature 0.026/0.038, 8 excludes, self-collision on, base+JT128, default_q [0,0.9,-1.8,0])",
                "environment = official options (timestep 0.005, implicitfast, iterations 10, ls_iterations 20, tolerance 1e-8, cone pyramidal, solver newton)",
                "contacts = official terrain solref 0.02 + robot 0.01 -> effective 0.015; friction 1.0; condim 6",
                "control = official affine PD actuators with official fixed gains (no per-skill kp/kd blending) + PMSM envelope clip every 5 ms substep",
                "world = KEEP our unified 14x12 m world map (not replaced by the official infinite plane)",
                "AnyMotion = same robot / env / world; only reset-to-reference-frame and pad placement per clip; no option/contact switching",
                "FSM skills (FACTORY_STAND, FLATWALK v449 family, GETUP, BACKFLIP, SIDEFLIP, SPIN, TRICKS, STUNT 11, stair assist/guards) all run on the official robot + official env + official gains",
                "legacy: flat/as2w_scene.xml (world + our Y23 robot) and the dual-contract code stay available as rollback (`--model flat/as2w_scene.xml`, baseline commit " + BASELINE_COMMIT + ")",
            ],
            "requires": [
                "per AGENTS §1.2: runtime flags (robot model, kp/kd, env) changing = new policy version -> new policy_id + full re-eval / retraining for v449 family and GETUP; old eval results cannot be reused",
                "re-tune / re-validate hand-tuned assets: BACKFLIP/SIDEFLIP tapes + landing holds, SPIN, TRICKS, STUNT 11",
                "re-validate stair assist / entry gates / guard thresholds / stand-blend timings (measured drift under mjlab env alone: stair lateral 0.53 m, backflip landing 0.57 m, sideflip phase changed)",
                "full regression: test_flip_chain, test_stair_assist, verify_v441/v398, entry matrices, AnyMotion 104/104 in-world, pad/PTY E2E, P3 GUI; baseline tag + rollback",
            ],
            "plan_doc": "docs/global-unify-mjlab-plan-20261216.md",
        },
    }
    return cfg


def build_manifest(config, robot_xml_hash):
    files = []
    files += [("assets/anymotion/policy.onnx", ANY / "policy.onnx")]
    files += [("assets/anymotion/" + p.name, p) for p in sorted(ANY.iterdir()) if p.is_file() and p.suffix in (".xml", ".json")]
    files += [("assets/anymotion/reference/" + p.name, p) for p in sorted((ANY / "reference").glob("*.bin"))]
    files += [("flat/meshes/" + p.name, p) for p in sorted((FLAT / "meshes").glob("*.STL"))]
    files += [("flat/" + p.name, p) for p in sorted(FLAT.iterdir()) if p.is_file() and p.suffix in (".xml", ".py")]
    files += [("tools/" + p.name, p) for p in sorted((ROOT / "tools").iterdir())
              if p.is_file() and p.name in ("anymotion_core.py", "anymotion_run.py", "pack_official_mjlab.py")]
    files += [("official_mjlab/" + p.name, p) for p in sorted(OUT.iterdir())
              if p.is_file() and p.name in ("official_mjlab.json", "robot_as2w_official.xml", "provenance.json")]
    lines = []
    for rel, p in files:
        lines.append(f"{sha256(p)}  {rel}")
    return lines


def build_archive(cfg):
    DIST.mkdir(exist_ok=True)
    items = []  # (arc_rel, src or bytes)
    items.append(("README.md", (OUT / "README.md").read_bytes()))
    for rel in ("official_mjlab.json", "robot_as2w_official.xml", "provenance.json", "SHA256SUMS", "README.md"):
        p = OUT / rel
        if p.is_file():
            items.append(("official_mjlab/" + rel, p.read_bytes()))
    for rel in ("flat/as2w_scene.xml", "flat/as2w_scene_any.xml", "flat/make_world.py", "flat/make_any_scene.py"):
        items.append((rel, (ROOT / rel).read_bytes()))
    for p in sorted((FLAT / "src").iterdir()):
        if p.is_file():
            items.append(("flat/src/" + p.name, p.read_bytes()))
    for p in sorted((FLAT / "meshes").glob("*.STL")):
        items.append(("flat/meshes/" + p.name, p.read_bytes()))
    for rel in ("policy.onnx", "policy_spec.json", "clips.json", "golden.json", "cpu_eval.json",
                "scene.xml", "scene_323.xml", "README.md"):
        items.append(("assets/anymotion/" + rel, (ANY / rel).read_bytes()))
    for p in sorted((ANY / "reference").glob("*.bin")):
        items.append(("assets/anymotion/reference/" + p.name, p.read_bytes()))
    for rel in ("tools/anymotion_core.py", "tools/anymotion_run.py", "tools/pack_official_mjlab.py"):
        items.append((rel, (ROOT / rel).read_bytes()))
    for rel in ("eval/anymotion/inworld_rerun.csv", "eval/anymotion/inworld_rerun_20261216.log",
                "eval/anymotion/official_skills.csv", "eval/anymotion/official_bestpt_cpu_eval.json",
                "eval/anymotion/official_released_onnx_cpu_eval.json", "eval/anymotion/official_published_cpu_eval.json",
                "eval/anymotion/xml_scene_rerun.csv", "eval/anymotion/README.md", "eval/anymotion/repro-20261216-README.md"):
        items.append((rel, (ROOT / rel).read_bytes()))
    for p in sorted((ROOT / "eval" / "anymotion" / "config_experiments_20261216").iterdir()):
        if p.is_file():
            items.append(("eval/anymotion/config_experiments_20261216/" + p.name, p.read_bytes()))
    for rel in ("docs/anymotion-inworld-config-20261216.md", "docs/global-unify-mjlab-plan-20261216.md"):
        p = ROOT / rel
        if p.is_file():
            items.append((rel, p.read_bytes()))
    # archive-root checksum manifest over everything except SHA256SUMS
    items.sort(key=lambda kv: kv[0])
    sums = "\n".join(f"{hashlib.sha256(data).hexdigest()}  {rel}" for rel, data in items) + "\n"
    items.append(("SHA256SUMS", sums.encode()))
    # deterministic tar.gz (fixed mtime, sorted entries)
    if ARCHIVE.exists():
        ARCHIVE.unlink()
    with open(ARCHIVE, "wb") as raw:
        with gzip.GzipFile(filename="", mode="wb", fileobj=raw, compresslevel=6, mtime=0) as gz:
            with tarfile.open(fileobj=gz, mode="w") as tf:
                for rel, data in sorted(items):
                    ti = tarfile.TarInfo(PKG + "/" + rel)
                    ti.size = len(data)
                    ti.mtime = 0
                    ti.mode = 0o644
                    ti.uid = ti.gid = 0
                    ti.uname = ti.gname = "root"
                    import io
                    tf.addfile(ti, io.BytesIO(data))
    digest = sha256(ARCHIVE)
    (DIST / (PKG + ".tar.gz.sha256")).write_text(f"{digest}  {ARCHIVE.name}\n", encoding="utf-8", newline="\n")
    n_files = len(items)
    print(f"archive: {ARCHIVE} ({ARCHIVE.stat().st_size/1e6:.1f} MB, {n_files} files) sha256={digest}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-archive", action="store_true")
    a = ap.parse_args()
    OUT.mkdir(exist_ok=True)
    robot_xml = build_robot_only_xml()
    (OUT / "robot_as2w_official.xml").write_text(robot_xml, encoding="utf-8", newline="\n")
    robot_hash = sha256(OUT / "robot_as2w_official.xml")
    cfg = parse_config()
    cfg["robot"]["robot_only_mjcf"] = {
        "file": "official_mjlab/robot_as2w_official.xml", "sha256": robot_hash,
        "description": "official robot/* subtree + official options/actuators/excludes/keyframe; "
                       "meshdir=../flat/meshes; no terrain; ccd_iterations omitted for mujoco 3.2.3 compat",
    }
    cfg["assets_sha256"] = {
        "assets/anymotion/scene.xml": sha256(ANY / "scene.xml"),
        "assets/anymotion/scene_323.xml": sha256(ANY / "scene_323.xml"),
        "assets/anymotion/policy_spec.json": sha256(ANY / "policy_spec.json"),
        "assets/anymotion/clips.json": sha256(ANY / "clips.json"),
        "flat/as2w_scene.xml": sha256(FLAT / "as2w_scene.xml"),
        "flat/as2w_scene_any.xml": sha256(FLAT / "as2w_scene_any.xml"),
        "tools/anymotion_core.py": sha256(ROOT / "tools" / "anymotion_core.py"),
    }
    (OUT / "official_mjlab.json").write_text(json.dumps(cfg, ensure_ascii=False, indent=1) + "\n",
                                              encoding="utf-8", newline="\n")
    prov = {
        "schema": "as2w-official-mjlab-provenance/v1", "generated_at": DATE,
        "any_motion": {
            "project": "AnyMotion", "tag": "v0.1.0", "commit": ANYMOTION_COMMIT,
            "policy_onnx_sha256": POLICY_SHA, "best_pt_sha256": BESTPT_SHA,
            "official_mujoco_version": cfg["source"]["official_mujoco_version"],
            "assets": {"policy.onnx": "Release web/policy.onnx (SHA-256 verified)",
                       "reference/*.bin": "release to_trajectories.tar.gz -> outputs/anyflip/motions/as2w/*.npz -> 50 Hz reference .bin (515 float32/frame)",
                       "scene.xml": "Release scene.mjb/scene.xml; only meshdir changed to ../../flat/meshes (18 STL byte-identical to Release assets)",
                       "scene_323.xml": "scene.xml with mujoco-3.2.3-incompatible attrs removed: texture colorspace, light type, option ccd_iterations (behaviour equivalent; 104/104 strict in 3.2.3)",
                       "policy_spec.json / clips.json / golden.json / cpu_eval.json": "Release deploy/eval metadata"},
            "note": "official source scripts are NOT redistributed; contract re-implemented from the Release assets in tools/anymotion_core.py and verified against official CPU eval JSONs",
        },
        "repo": {"url": "https://github.com/YuTaoV5/as2w-fsm", "baseline_commit": BASELINE_COMMIT,
                 "baseline_date": DATE,
                 "baseline": "dual-contract in-world AnyMotion: our Y23 robot + official robot/*; official robot/env only during AnyMotion clips"},
        "verification": {
            "official_scene_323_mujoco_3_2_3": "104/104 tracked_to_end & strict; pass/fail agree 104/104 with eval/anymotion/official_skills.csv",
            "in_world_single_session_104": "104/104 strict; agree 104/104 with standalone; max diff drot 0.0017 deg, ori_end 0.0046 deg, z_max 0, xy_end 0.0003 m; our robot upright 1.0; 37 s headless",
            "combined_model_vs_standalone": "104/104 full & strict; agree 104/104; max diff drot 0.007 deg, ori_end 0.01 deg, z_max 0.3 mm, xy_end 3.6 mm (official env, our robot standing aside)",
            "config_experiments": "A official 104/104 (diff <=0.007 deg / 3.6 mm); B official opts+FSM contacts 104/104 (diff 5.26 deg / 83.9 mm); C FSM opts+official contacts 104/104 (15.52 deg / 58.0 mm); D FSM all 104/104 (16.35 deg / 118.3 mm) -> dual-contract isolation chosen; see eval/anymotion/config_experiments_20261216/",
            "fsm_skills_under_mjlab_env": "walk OK; backflip landing shifted 0.57 m; sideflip still in state at 3.6 s; stairs lateral 0.53 m -> FSM kept on its validated env in baseline",
            "tests": "test_mimic_combo, test_anymotion_world, test_gamepad_unit, test_v398_unit, test_flip_chain (legacy+combined), test_stair_assist (legacy+combined), PTY keyboard E2E, virtual DualSense E2E",
        },
        "environment": {
            "p3_fsm_venv": "/home/robot/venvs/mujoco: python 3.12, mujoco 3.2.3, onnxruntime 1.23.2, numpy 2.5.5",
            "p3_any_venv": "/home/robot/venvs/supermimic: mujoco 3.11.0, onnxruntime 1.32.0 (used for initial official reproduction)",
            "sim_only": "all results are MuJoCo simulation; no real-robot motion / LowCmd was issued; simulation pass != hardware",
        },
        "generated_by": "tools/pack_official_mjlab.py",
    }
    (OUT / "provenance.json").write_text(json.dumps(prov, ensure_ascii=False, indent=1) + "\n",
                                         encoding="utf-8", newline="\n")
    manifest = build_manifest(cfg, robot_hash)
    (OUT / "SHA256SUMS").write_text("\n".join(manifest) + "\n", encoding="utf-8", newline="\n")
    print(f"wrote {OUT}/official_mjlab.json, robot_as2w_official.xml, provenance.json, SHA256SUMS "
          f"({len(manifest)} manifest entries)")
    if not a.no_archive:
        build_archive(cfg)


if __name__ == "__main__":
    main()
