"""Unit tests for the Stunt42 / AnyMotion key-combo palette and asset indexes (no MuJoCo).

Run from the repo root:  python tests/test_mimic_combo.py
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
    # Stunt: x + 42 + newline
    assert c.feed("x") == {"type": "start", "mode": "stunt"}
    assert c.feed("4")["buf"] == "4"
    assert c.feed("2")["buf"] == "42"
    assert c.feed("\n") == {"type": "run", "mode": "stunt", "index": 42}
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


def test_indexes():
    idx = A.load_mimic_indexes(_ROOT)
    st, an = idx["stunt"], idx["anymotion"]
    assert st is not None and an is not None, "indexes missing"
    assert len(st["runs"]) == 42 and len(an["clips"]) == 104
    # anymotion families
    fam = {}
    for c in an["clips"]:
        fam[c["family"]] = fam.get(c["family"], 0) + 1
    assert fam == {"pitch": 35, "twist": 18, "roll": 18, "jump": 27, "transition": 6}, fam
    for c in an["clips"]:
        assert (_os.path.join(_ROOT, "assets/anymotion/reference", c["clip"] + ".bin")) and \
               _os.path.isfile(_os.path.join(_ROOT, "assets/anymotion/reference", c["clip"] + ".bin")), c["clip"]
    # stunt: files exist; refs carry targets; ref-mode refs carry init pose; control_* are settle
    for r in st["runs"]:
        assert _os.path.isfile(_os.path.join(_ROOT, r["onnx"])), r["onnx"]
        rp = _os.path.join(_ROOT, r["ref"])
        assert _os.path.isfile(rp), rp
        d = np.load(rp)
        assert "targets" in d.files and d["targets"].ndim == 2 and d["targets"].shape[1] == 16, r["run"]
        if r["reset_mode"] == "ref":
            assert "init_qpos" in d.files and "init_qvel" in d.files, r["run"]
        else:
            assert r["run"].startswith("control_"), r["run"]
    assert st["pass_counts"]["eval_pass"] == 1
    assert st["pass_counts"]["eval_pass_functional"] == 6
    assert st["pass_counts"]["eval_pass_track"] == 1
    assert [r["run"] for r in st["runs"] if r["eval_pass"]] == ["Q2Q_jump_s0_100iter_redo"]
    # lookups
    assert A.find_stunt_run(st, 33)["run"] == "Q2Q_jump_s0_100iter_redo"
    assert A.find_stunt_run(st, 0) is None and A.find_stunt_run(st, 43) is None
    assert A.find_anymotion_clip(an, 100)["clip"] == "Q2Q_jump"
    assert A.find_anymotion_clip(an, 0) is None and A.find_anymotion_clip(an, 105) is None
    # anymotion scene uses the shared meshes (no duplicate 30 MB assets dir)
    scene = open(_os.path.join(_ROOT, "assets/anymotion/scene.xml"), encoding="utf-8").read()
    assert 'meshdir="../../flat/meshes"' in scene
    assert not _os.path.isdir(_os.path.join(_ROOT, "assets/anymotion/assets"))
    print("indexes OK")


def test_reset_fallback_contract():
    """StuntMimic must accept refs without init_qpos (legacy warmstarts) via settle reset."""
    src = open(p, encoding="utf-8").read()
    assert "if self.reset_mode != \"ref\" or self.init_qpos is None or self.init_qvel is None:" in src
    assert "STUNT_PT = (6.0, -8.0)" in src
    assert "auto_getup" in src
    print("reset fallback OK")


if __name__ == "__main__":
    test_combo_parser()
    test_indexes()
    test_reset_fallback_contract()
    print("ALL MIMIC COMBO/INDEX TESTS PASSED")
