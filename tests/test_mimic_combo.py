"""Unit tests for the Stunt42 / AnyMotion libraries, key-combo palette and gamepad combos.

No MuJoCo needed.  Run from the repo root:  python tests/test_mimic_combo.py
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

KEPT = ["H2Q_jump_s0", "Q2Q_back360_s436_warm_opt", "Q2Q_jump_s0",
        "Q2Q_jump_s0_100iter_redo", "Q2Q_left360_s450_dr", "control_backflip_s436"]
SRC_INDEX = [12, 29, 32, 33, 39, 41]
ANY_PAD_CLIPS = ["F2F_back360", "Q2Q_jump", "Q2Q_left360",
                 "F2F_back180_twist180_approx", "F2F_back720", "Q2Q_back720"]
FAMILY_FIRST = {"pitch": 2, "twist": 1, "roll": 10, "jump": 7, "transition": 12}


def test_combo_parser():
    c = A.MimicCombo()
    assert not c.active and c.feed("w") is None
    # AnyMotion: y + 1 0 + backspace + 4 + Enter -> #14
    assert c.feed("y") == {"type": "start", "mode": "anymotion"}
    assert c.feed("1")["buf"] == "1"
    assert c.feed("0")["buf"] == "10"
    assert c.feed("\x7f")["buf"] == "1"
    assert c.feed("4")["buf"] == "14"
    assert c.feed("\r") == {"type": "run", "mode": "anymotion", "index": 14}
    assert not c.active and c.buf == ""
    # Stunt: x + 6 + newline
    assert c.feed("x") == {"type": "start", "mode": "stunt"}
    assert c.feed("6")["buf"] == "6"
    assert c.feed("\n") == {"type": "run", "mode": "stunt", "index": 6}
    # list
    assert c.feed("y") == {"type": "start", "mode": "anymotion"}
    assert c.feed("?") == {"type": "list", "mode": "anymotion"}
    assert not c.active
    # Esc cancels and swallows an ESC [ A arrow-key tail
    assert c.feed("x") == {"type": "start", "mode": "stunt"}
    assert c.feed("\x1b") == {"type": "cancel"}
    assert c.feed("[") is None and c.feed("A") is None
    assert c.feed("w") is None            # normal key handling resumes
    # any other char cancels; empty Enter cancels; >3 digits capped
    assert c.feed("y")["type"] == "start"
    assert c.feed("q") == {"type": "cancel"}
    assert c.feed("x")["type"] == "start"
    assert c.feed("\r") == {"type": "cancel"}
    c.feed("y")
    for ch in "1234":
        c.feed(ch)
    assert c.buf == "123"
    assert c.feed("\r") == {"type": "run", "mode": "anymotion", "index": 123}
    print("combo parser OK")


def test_stunt42_library():
    idx = A.load_mimic_indexes(_ROOT)
    st, an = idx["stunt"], idx["anymotion"]
    assert st is not None and an is not None, "indexes missing"
    runs = st["runs"]
    # only the 6 delivery-functional (sim-successful) runs are kept, renumbered 1..6
    assert len(runs) == 6, len(runs)
    assert [r["run"] for r in runs] == KEPT, [r["run"] for r in runs]
    assert [r["src_index"] for r in runs] == SRC_INDEX
    assert [r["index"] for r in runs] == [1, 2, 3, 4, 5, 6]
    assert all(r["eval_pass_functional"] for r in runs)
    assert [r["run"] for r in runs if r["eval_pass"]] == ["Q2Q_jump_s0_100iter_redo"]
    assert [r["run"] for r in runs if r["eval_pass_track"]] == ["Q2Q_jump_s0_100iter_redo"]
    assert st["pass_counts"]["eval_pass"] == 1
    assert st["pass_counts"]["eval_pass_functional"] == 6
    assert st["pass_counts"]["eval_pass_track"] == 1
    # files: 6 onnx, 5 refs; every kept run's onnx/ref exist; ref-mode refs carry init pose
    onnx = sorted(f for f in _os.listdir(_os.path.join(_ROOT, "policies/stunt_runs")) if f.endswith(".onnx"))
    refs = sorted(f for f in _os.listdir(_os.path.join(_ROOT, "assets/stunt_runs")) if f.endswith(".npz"))
    assert len(onnx) == 6, onnx
    assert len(refs) == 5, refs
    for r in runs:
        assert _os.path.isfile(_os.path.join(_ROOT, r["onnx"])), r["onnx"]
        rp = _os.path.join(_ROOT, r["ref"])
        assert _os.path.isfile(rp), rp
        d = np.load(rp)
        assert "targets" in d.files and d["targets"].ndim == 2 and d["targets"].shape[1] == 16, r["run"]
        if r["reset_mode"] == "ref":
            assert "init_qpos" in d.files and "init_qvel" in d.files, r["run"]
        else:
            assert r["run"].startswith("control_"), r["run"]
    assert {r["ref"] for r in runs} == {
        "assets/stunt_runs/refs__H2Q_jump.npz", "assets/stunt_runs/refs_opt__Q2Q_back360.npz",
        "assets/stunt_runs/refs__Q2Q_jump.npz", "assets/stunt_runs/refs_opt__Q2Q_left360.npz",
        "assets/stunt_runs/warmstarts__backflip-reference.npz"}
    assert A.find_stunt_run(st, 4)["run"] == "Q2Q_jump_s0_100iter_redo"
    assert A.find_stunt_run(st, 0) is None and A.find_stunt_run(st, 7) is None
    for i, r in enumerate(runs, 1):
        assert A.find_stunt_run(st, i)["run"] == r["run"]
    print("Stunt42 library OK (6 runs, 6 onnx, 5 refs)")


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
        assert clips[i_ - 1]["family"] == f_
        assert all(c["index"] >= i_ for c in clips if c["family"] == f_)  # first of family
    assert len({0, 1}) == 2 and A.find_anymotion_clip(an, 0) is None and A.find_anymotion_clip(an, 105) is None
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
    assert gp._hat_action(0, -1) == ("d-pad", "jump")
    # L2 held: Stunt42 combos
    gp.axes[2] = 255
    assert gp._button_press("square") == ("pad:l2+square", "stunt1")
    assert gp._button_press("triangle") == ("pad:l2+triangle", "stunt2")
    assert gp._button_press("circle") == ("pad:l2+circle", "stunt3")
    assert gp._button_press("cross") == ("pad:l2+cross", "stunt4")
    assert gp._button_press("l1") == ("pad:l2+l1", "stunt5")
    assert gp._button_press("r1") == ("pad:l2+r1", "stunt6")
    assert gp._button_press("l3") == ("pad:l2+l3", "stunt_list")
    assert gp._button_press("r3") == ("pad:l2+r3", "stunt_repeat")
    assert gp._button_press("select") == ("select", "passive")      # unmapped -> normal
    assert gp._hat_action(-1, 0) == ("pad:l2+d-pad", "stunt_prev")
    assert gp._hat_action(1, 0) == ("pad:l2+d-pad", "stunt_next")
    assert gp._hat_action(0, -1) == ("pad:l2+d-pad", None)
    # R2 held: AnyMotion combos
    gp.axes[2] = 0
    gp.axes[5] = 255
    assert gp._button_press("square") == ("pad:r2+square", "any1")
    assert gp._button_press("triangle") == ("pad:r2+triangle", "any2")
    assert gp._button_press("circle") == ("pad:r2+circle", "any3")
    assert gp._button_press("cross") == ("pad:r2+cross", "any4")
    assert gp._button_press("l1") == ("pad:r2+l1", "any5")
    assert gp._button_press("r1") == ("pad:r2+r1", "any6")
    assert gp._button_press("l3") == ("pad:r2+l3", "any_list")
    assert gp._button_press("r3") == ("pad:r2+r3", "any_repeat")
    assert gp._hat_action(-1, 0) == ("pad:r2+d-pad", "any_prev")
    assert gp._hat_action(1, 0) == ("pad:r2+d-pad", "any_next")
    assert gp._hat_action(0, -1) == ("pad:r2+d-pad", "any_fam_prev")
    assert gp._hat_action(0, 1) == ("pad:r2+d-pad", "any_fam_next")
    gp.axes[5] = 0
    assert gp._hat_action(0, -1) == ("d-pad", "jump")
    print("pad combo tables OK")


def test_reset_fallback_contract():
    """StuntMimic must accept refs without init_qpos (legacy warmstarts) via settle reset."""
    src = open(p, encoding="utf-8").read()
    assert "if self.reset_mode != \"ref\" or self.init_qpos is None or self.init_qvel is None:" in src
    assert "STUNT_PT = (6.0, -8.0)" in src
    assert "auto_getup" in src
    print("reset fallback OK")


if __name__ == "__main__":
    test_combo_parser()
    test_stunt42_library()
    test_anymotion_library_and_pad_map()
    test_pad_combo_tables()
    test_reset_fallback_contract()
    print("ALL MIMIC COMBO/INDEX/PAD TESTS PASSED")
