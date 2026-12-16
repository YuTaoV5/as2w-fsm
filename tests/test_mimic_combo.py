"""Unit tests for the AnyMotion library, key-combo palette and gamepad R2 combos.

No MuJoCo needed.  Run from the repo root:  python tests/test_mimic_combo.py
(Stunt42 was removed 2026-12-16: final-state-only checks were not enough.)
"""
import importlib.util
import sys
import types
import os as _os

import numpy as np

import os as _os2, sys as _sys2
_sys2.path.insert(0, _os2.path.dirname(_os2.path.dirname(_os2.path.abspath(__file__))))

sys.modules.setdefault("mujoco", types.ModuleType("mujoco"))
_ROOT = _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))
p = _os.path.join(_ROOT, "as2w_fsm.py")
spec = importlib.util.spec_from_file_location("as2w_fsm", p)
A = importlib.util.module_from_spec(spec)
spec.loader.exec_module(A)

ANY_PAD_CLIPS = ["F2F_back360", "Q2Q_jump", "Q2Q_left360",
                 "F2F_back180_twist180_approx", "F2F_back720", "Q2Q_back720"]
FAMILY_FIRST = {"pitch": 2, "twist": 1, "roll": 10, "jump": 7, "transition": 12}


def test_combo_parser():
    c = A.MimicCombo()
    assert A.MimicCombo.PREFIX == {"y": "anymotion"}
    assert not c.active and c.feed("w") is None
    assert c.feed("x") is None            # Stunt42 prefix removed: x is a normal key now
    # AnyMotion: y + 1 0 + backspace + 4 + Enter -> #14
    assert c.feed("y") == {"type": "start", "mode": "anymotion"}
    assert c.feed("1")["buf"] == "1"
    assert c.feed("0")["buf"] == "10"
    assert c.feed("\x7f")["buf"] == "1"
    assert c.feed("4")["buf"] == "14"
    assert c.feed("\r") == {"type": "run", "mode": "anymotion", "index": 14}
    assert not c.active and c.buf == ""
    # list
    assert c.feed("y") == {"type": "start", "mode": "anymotion"}
    assert c.feed("?") == {"type": "list", "mode": "anymotion"}
    assert not c.active
    # Esc cancels and swallows an ESC [ A arrow-key tail
    assert c.feed("y") == {"type": "start", "mode": "anymotion"}
    assert c.feed("\x1b") == {"type": "cancel"}
    assert c.feed("[") is None and c.feed("A") is None
    assert c.feed("w") is None            # normal key handling resumes
    # any other char cancels; empty Enter cancels; >3 digits capped
    assert c.feed("y")["type"] == "start"
    assert c.feed("q") == {"type": "cancel"}
    assert c.feed("y")["type"] == "start"
    assert c.feed("\r") == {"type": "cancel"}
    c.feed("y")
    for ch in "1234":
        c.feed(ch)
    assert c.buf == "123"
    assert c.feed("\r") == {"type": "run", "mode": "anymotion", "index": 123}
    print("combo parser OK")


def test_stunt42_removed():
    assert not _os.path.exists(_os.path.join(_ROOT, "policies", "stunt_runs"))
    assert not _os.path.exists(_os.path.join(_ROOT, "assets", "stunt_runs"))
    idx = A.load_mimic_indexes(_ROOT)
    assert set(idx.keys()) == {"anymotion"}, idx.keys()
    src = open(p, encoding="utf-8").read()
    for gone in ("STUNTRUN", "policies/stunt_runs", "COMBO_DPAD_L2", "find_stunt_run"):
        # only comments may mention the removal; no live code may reference these
        live = [ln for ln in src.splitlines() if gone in ln and not ln.strip().startswith("#")]
        assert not live, (gone, live[:3])
    # L2 combos now exist only for AnyMotion loop/list (Stunt42 L2 tape combos are gone)
    live = [(i + 1, ln) for i, ln in enumerate(src.splitlines())
            if ("COMBO_BTN_L2" in ln or "l2+" in ln.lower()) and not ln.strip().startswith("#")
            and "已全部移除" not in ln and "removed" not in ln.lower()]
    assert live and all("stunt" not in ln.lower() for _, ln in live), live[:3]
    l2 = [ln for ln in src.splitlines() if "COMBO_BTN_L2 =" in ln and not ln.strip().startswith("#")]
    assert len(l2) == 1 and "any_loop" in l2[0] and "any_list" in l2[0], l2
    # legacy single-tape STUNT..STUNT11 keys stay (from the earlier delivery)
    assert '"STUNT11": StuntMimic' in src and '"j": "STUNT"' in src
    print("Stunt42 removal OK (legacy j..p STUNT untouched)")


def test_anymotion_library_and_pad_map():
    an = A.load_mimic_indexes(_ROOT)["anymotion"]
    clips = an["clips"]
    assert len(clips) == 104
    fam = {}
    for c in clips:
        fam[c["family"]] = fam.get(c["family"], 0) + 1
    assert fam == {"pitch": 35, "twist": 18, "roll": 18, "jump": 27, "transition": 6}, fam
    for c in clips:
        assert _os.path.isfile(_os.path.join(_ROOT, "assets/anymotion/reference", c["clip"] + ".bin")), c["clip"]
    # gamepad R2 + □ △ ○ × L1 R1 highlights
    assert A.ANYMOTION_PAD == (2, 100, 103, 1, 3, 96)
    got = [A.find_anymotion_clip(an, i)["clip"] for i in A.ANYMOTION_PAD]
    assert got == ANY_PAD_CLIPS, got
    # family cursor jumps (R2 + ↑/↓) land on these first clips
    for f_, i_ in FAMILY_FIRST.items():
        assert A.find_anymotion_clip(an, i_)["family"] == f_, (f_, i_)
        assert all(c["index"] >= i_ for c in clips if c["family"] == f_)  # first of family
    assert A.find_anymotion_clip(an, 0) is None and A.find_anymotion_clip(an, 105) is None
    # scene uses the shared meshes (no duplicate 30 MB assets dir)
    scene = open(_os.path.join(_ROOT, "assets/anymotion/scene.xml"), encoding="utf-8").read()
    assert 'meshdir="../../flat/meshes"' in scene
    assert not _os.path.isdir(_os.path.join(_ROOT, "assets/anymotion/assets"))
    print("AnyMotion library + pad map OK (104 clips)")


def test_pad_combo_tables():
    gp = A.Gamepad(verbose=False)
    gp.axes = {0: 128, 1: 127, 2: 0, 3: 128, 4: 127, 5: 0, 16: 0, 17: 0}
    gp.hat = (0, 0)
    # no modifier: original mapping
    assert gp._button_press("square") == ("square", "walk")
    assert gp._button_press("r3") == ("r3", "repeat_mimic")
    assert gp._button_press("l3") == ("l3", "any_list")
    assert gp._hat_action(0, -1) == ("d-pad", "jump")
    # L2 held: only R3 = loop, L3 = list; other buttons keep their normal action
    gp.axes[2] = 255
    assert gp._button_press("square") == ("square", "walk")
    assert gp._button_press("cross") == ("cross", "stop")
    assert gp._button_press("r1") == ("r1", "backflip")
    assert gp._button_press("r3") == ("pad:l2+r3", "any_loop")
    assert gp._button_press("l3") == ("pad:l2+l3", "any_list")
    assert gp._hat_action(-1, 0) == ("d-pad", "twist")
    gp.axes[2] = 0
    # R2 held: AnyMotion combos
    gp.axes[5] = 255
    assert gp._button_press("square") == ("pad:r2+square", "any1")
    assert gp._button_press("triangle") == ("pad:r2+triangle", "any2")
    assert gp._button_press("circle") == ("pad:r2+circle", "any3")
    assert gp._button_press("cross") == ("pad:r2+cross", "any4")
    assert gp._button_press("l1") == ("pad:r2+l1", "any5")
    assert gp._button_press("r1") == ("pad:r2+r1", "any6")
    assert gp._button_press("l3") == ("pad:r2+l3", "any_list")
    assert gp._button_press("r3") == ("pad:r2+r3", "any_repeat")
    assert gp._button_press("select") == ("select", "passive")      # unmapped -> normal
    assert gp._hat_action(-1, 0) == ("pad:r2+d-pad", "any_prev")
    assert gp._hat_action(1, 0) == ("pad:r2+d-pad", "any_next")
    assert gp._hat_action(0, -1) == ("pad:r2+d-pad", "any_fam_prev")
    assert gp._hat_action(0, 1) == ("pad:r2+d-pad", "any_fam_next")
    gp.axes[5] = 0
    assert gp._hat_action(0, -1) == ("d-pad", "jump")
    print("pad combo tables OK (R2 = AnyMotion; L2+R3 = loop; L2+L3/L3 = list; L2 alone fine-speed)")


def test_inworld_defaults():
    """Unified migration (2026-12-16): default map = world + official robot ONLY; AnyMotion
    runs in-world on the same robot/env (no dual robot, no env switching); queue/loop keys."""
    src = open(p, encoding="utf-8").read()
    assert 'default="flat/as2w_scene_official.xml"' in src
    assert "class AnyMotionWorld" in src
    assert "class MimicCombo" in src and 'PREFIX = {"y": "anymotion"}' in src
    for tok in ("any_loop_toggle", "any_loop", "any_repeat", "any_fam_prev", "suppress_move",
                "ANYMOTION_PAD", "def toggle_loop", "def repeat_last", "_pmsm_clip"):
        assert tok in src, tok
    # dual-contract machinery / old robot must be gone from live code
    for gone in ("set_official_robot", "official_geoms", "solref_changed", "enter_mode",
                 "_force_stand_gains", "flat/as2w_scene_any.xml"):
        assert gone not in src, gone
    assert _os.path.isfile(_os.path.join(_ROOT, "flat", "as2w_scene_official.xml"))
    assert _os.path.isfile(_os.path.join(_ROOT, "flat", "make_official_scene.py"))
    assert _os.path.isfile(_os.path.join(_ROOT, "official_mjlab", "robot_as2w_official.xml"))
    assert _os.path.isfile(_os.path.join(_ROOT, "tools", "anymotion_core.py"))
    # legacy baseline models stay for rollback (git tag baseline-dual-contract)
    assert _os.path.isfile(_os.path.join(_ROOT, "flat", "as2w_scene_any.xml"))
    assert _os.path.isfile(_os.path.join(_ROOT, "flat", "as2w_scene.xml"))
    print("unified defaults OK (flat/as2w_scene_official.xml + single official robot/env + queue/loop keys)")


if __name__ == "__main__":
    test_combo_parser()
    test_stunt42_removed()
    test_anymotion_library_and_pad_map()
    test_pad_combo_tables()
    test_inworld_defaults()
    print("ALL MIMIC COMBO/INDEX/PAD TESTS PASSED")
