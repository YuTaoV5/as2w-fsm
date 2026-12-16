"""官方 AnyMotion 独立脚本 anymotion.py 测试（长程：播完不回起点、位置累积）。

    cd <repo-root> && python tests/test_anymotion_long.py      (需要 mujoco + onnxruntime)
"""
import os as _os
import sys as _sys

_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))

import csv
import json
import subprocess
import tempfile
import types
from pathlib import Path

import anymotion as AM

ROOT = _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))


def run_cli(*args, timeout=600):
    cmd = [_sys.executable, _os.path.join(ROOT, "anymotion.py"), *args]
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=timeout)
    assert r.returncode == 0, f"rc={r.returncode}\nSTDOUT:\n{r.stdout[-2000:]}\nSTDERR:\n{r.stderr[-2000:]}"
    return r.stdout


def read_csv(path):
    with open(path, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def test_sequence_logic():
    """队列/循环/按键/家族逻辑（不加载 MuJoCo）。"""
    s = object.__new__(AM.AnyMotionSession)
    s.quiet = True
    s.buf = ""
    s.loop = False
    s.paused = False
    s.running = True
    s.queue = []
    s.active = False
    s.cur = None
    s.last = None
    s.cursor = 2
    s.n = 104
    s.start = (0.0, 0.0)
    s.player = types.SimpleNamespace(reset_state=lambda: None)
    s._root_xy = lambda: (0.0, 0.0)
    s.reset_start = lambda: s.queue.clear()
    names = ["F2F_back180_twist180_approx", "F2F_back360", "F2F_back720", "F2F_front180_twist180_approx",
             "F2F_front360", "F2F_front720", "F2F_jump", "F2F_jump_yaw180", "F2F_jump_yaw360",
             "F2F_left360", "F2F_right360", "F2H", "F2H_back180"]
    fams = ["pitch", "twist", "roll", "jump", "transition"]
    s.clip_info = lambda idx: dict(index=int(idx), clip=names[int(idx) - 1] if int(idx) <= len(names) else f"c{idx}",
                                   family=fams[(int(idx) - 1) % len(fams)] if int(idx) <= len(names) else "pitch",
                                   frames=100)
    s.fam_order = fams
    s.fam_first = {f: i + 1 for i, f in enumerate(fams)}

    # parse clips
    assert AM.parse_clip_list("100,2, 103", [f"c{i}" for i in range(1, 105)]) == [100, 2, 103]
    assert AM.parse_clip_list("F2F_back360,5", list(AM.load_meta(Path(ROOT))["clips"].keys()))[0] == 2

    # keyboard: digits + Enter queues
    for ch in "100\n":
        s.apply_key(ch)
    assert s.queue == [100], s.queue
    s.apply_key("2")
    s.apply_key("\n")
    assert s.queue == [100, 2], s.queue
    # repeat last / next / prev / family
    s.last = 2
    s.apply_key("r")
    assert s.queue[-1] == 2
    s.apply_key("n")
    assert s.queue[-1] == 3
    s.apply_key("p")
    assert s.queue[-1] == 2
    before = s.clip_info(s.queue[-1])["family"]
    expect = s.fam_first[s.fam_order[(s.fam_order.index(before) + 1) % len(s.fam_order)]]
    s.apply_key("f")
    assert s.queue[-1] == expect, (before, expect, s.queue)
    # loop toggle
    s.apply_key("z")
    assert s.loop is True
    s.apply_key("z")
    assert s.loop is False
    # a = queue all 104
    s.queue = []
    s.apply_key("a")
    assert s.queue == list(range(1, 105)), len(s.queue)
    # s = stop and clear
    s.apply_key("\n")            # empty buffer -> no-op
    s.apply_key("s")
    assert s.queue == []
    # reset key (terminal uppercase R) clears explicitly
    s.queue = [3]
    s.apply_key("R")
    assert s.queue == []
    # gamepad action mapping
    s.queue = []
    s.handle_action("any1")
    assert s.queue == [AM.ANYMOTION_PAD[0]], s.queue
    s.queue = []
    s.last = 104
    s.handle_action("any_next")
    assert s.queue == [1], s.queue
    s.handle_action("any_prev")
    assert s.queue == [1, 104], s.queue
    s.queue = []
    s.last = 5
    s.handle_action("any_fam_next")
    fam = s.clip_info(5)["family"]
    assert s.queue[-1] == s.fam_first[s.fam_order[(s.fam_order.index(fam) + 1) % len(s.fam_order)]]
    s.queue = []
    s.handle_action("any2")
    assert s.queue == [AM.ANYMOTION_PAD[1]]
    s.stop(clear=True, reason="test")
    assert s.queue == [] and s.active is False
    print("sequence/keyboard/gamepad logic OK")


def test_headless_carry_and_long_horizon():
    """子集 2 轮 + 单动作 5 次：位置累积、锚点承接、不回起点、全 strict。"""
    tmp = tempfile.mkdtemp(prefix="any_long_")
    out1 = _os.path.join(tmp, "seq.csv")
    run_cli("--clips", "59,82,100,2", "--cycles", "2", "--headless", "--start", "1.5", "-0.5", "--out", out1)
    rows = read_csv(out1)
    assert len(rows) == 8, len(rows)
    assert [r["clip"] for r in rows] == ["H2Q", "Q2H", "Q2Q_jump", "F2F_back360"] * 2
    assert all(r["strict"] == "True" and r["full"] == "True" for r in rows), rows
    # no return to origin: first anchor = --start; each next anchor = previous end
    assert abs(float(rows[0]["anchor_x"]) - 1.5) < 1e-3 and abs(float(rows[0]["anchor_y"]) + 0.5) < 1e-3
    for i in range(1, len(rows)):
        assert abs(float(rows[i]["anchor_x"]) - float(rows[i - 1]["end_x"])) < 2e-3, (i, rows[i - 1], rows[i])
        assert abs(float(rows[i]["anchor_y"]) - float(rows[i - 1]["end_y"])) < 2e-3, (i, rows[i - 1], rows[i])
    for r in rows:
        assert abs(float(r["drift_x"])) < 0.6 and abs(float(r["drift_y"])) < 0.6, r
    # robot actually moved from start and stayed there (position carry, not reset)
    assert abs(float(rows[-1]["end_x"]) - 1.5) > 0.01 or abs(float(rows[-1]["end_y"]) + 0.5) > 0.01

    out2 = _os.path.join(tmp, "loop.csv")
    run_cli("--clips", "59", "--cycles", "5", "--headless", "--start", "0", "0", "--out", out2)
    rows = read_csv(out2)
    assert len(rows) == 5 and all(r["clip"] == "H2Q" and r["strict"] == "True" for r in rows), rows
    xs = [float(r["anchor_x"]) for r in rows]
    assert all(xs[i] < xs[i + 1] for i in range(len(xs) - 1)), xs          # long-horizon drift: +dx per clip
    ends = [float(r["end_x"]) for r in rows]
    assert all(abs(xs[i + 1] - ends[i]) < 2e-3 for i in range(len(xs) - 1)), (xs, ends)
    assert ends[-1] - float(rows[0]["anchor_x"]) > 0.7, (rows[0]["anchor_x"], ends[-1])   # accumulated, not reset
    # final position is NOT back at start
    assert abs(ends[-1]) > 0.7
    print(f"carry/long-horizon OK: 8-clip seq strict 8/8, anchors carry; H2Q x5 drifted {ends[-1]:+.2f} m (no reset)")


def test_all_104_long_horizon():
    """104 全序列：全 strict、锚点承接、最终位置≠起点、与官方表一致。"""
    tmp = tempfile.mkdtemp(prefix="any_all_")
    out = _os.path.join(tmp, "all.csv")
    stdout = run_cli("--all", "--headless", "--start", "0", "0", "--out", out,
                     "--compare", "eval/anymotion/official_skills.csv", timeout=900)
    rows = read_csv(out)
    assert len(rows) == 104, len(rows)
    strict = sum(1 for r in rows if r["strict"] == "True")
    full = sum(1 for r in rows if r["full"] == "True")
    assert full == 104 and strict == 104, (full, strict, [r["clip"] for r in rows if r["strict"] != "True"][:8])
    assert "104/104 pass/fail agree" in stdout, stdout[-1200:]
    for i in range(1, len(rows)):
        assert abs(float(rows[i]["anchor_x"]) - float(rows[i - 1]["end_x"])) < 2e-3, (i, rows[i - 1], rows[i])
        assert abs(float(rows[i]["anchor_y"]) - float(rows[i - 1]["end_y"])) < 2e-3, (i, rows[i - 1], rows[i])
    assert abs(float(rows[0]["anchor_x"])) < 1e-3
    final = (float(rows[-1]["end_x"]), float(rows[-1]["end_y"]))
    assert abs(final[0]) > 0.01 or abs(final[1]) > 0.01, final          # stays at end; no return
    drift = sum(float(r["path_m"]) for r in rows)
    assert drift > 20.0, drift
    print(f"all-104 long-horizon OK: strict 104/104, agree 104/104, anchors carry, "
          f"final=({final[0]:+.2f},{final[1]:+.2f}), path={drift:.1f} m (no return-to-origin)")


if __name__ == "__main__":
    test_sequence_logic()
    test_headless_carry_and_long_horizon()
    test_all_104_long_horizon()
    print("ALL ANYMOTION STANDALONE LONG-HORIZON TESTS PASSED")
