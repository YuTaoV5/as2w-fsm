"""SIM_ONLY integration test. Run on an isolated Xvfb display, no /dev/input access."""
import csv
import os
import struct
import sys
import time
import tempfile
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import mujoco.viewer
import numpy as np
import unified_fsm as U
from gamepad import Gamepad
from check_motion_catalog import physics


def main():
    read_fd, write_fd = os.pipe()
    real_launch = mujoco.viewer.launch_passive
    windows = []
    cwd = os.getcwd()
    pad = Gamepad()
    pad._find = lambda: (f"/proc/self/fd/{read_fd}", "simulated DualSense")
    h3d = "--h3d" in sys.argv
    model_name, prev = ("h3d_2250", "him_d04_pp5") if h3d else ("him_p9500_d05", "him_p9500_d04")
    fsm = U.UnifiedFSM(lane="flat", model=model_name)
    logs = tempfile.TemporaryDirectory()
    args = type("Args", (), dict(view="chase", anymotion_menu=False, no_log=False, console_log="none",
                                log_csv=str(Path(logs.name) / "pad.csv")))()
    model, data = fsm.sim.model, fsm.sim.data
    baseline = physics(model)
    saved = {}
    seen = []

    def report(*events):
        os.write(write_fd, b"".join(struct.pack("<qqHHi", 0, 0, *e)
                                    for e in (*events, (0, 0, 0))))

    def tap(name, *axes):
        button = Gamepad.BTN[name]
        report((1, button, 1), *axes)
        report((1, button, 0))

    def launch(*a, **kw):
        handle = real_launch(*a, **kw)
        windows.append(handle)
        assert len(windows) == 1 and a[0] is model and a[1] is data
        sync, texts = handle.sync, handle.set_texts
        frame = 0
        hud = ""

        def record(lines):
            nonlocal hud
            hud = " ".join(row[2] for row in lines)
            texts(lines)

        def tick():
            nonlocal frame
            sync()
            frame += 1
            assert fsm.sim.model is model and fsm.sim.data is data
            assert os.getcwd() == cwd and physics(model) == baseline
            if frame == 5:
                tap("r1")
            if frame == 10:
                assert fsm.lane == "lab" and fsm.state == "READY"
                tap("l1")
            if frame == 15:
                assert fsm.lane == "flat"
                report((3, 2, 255), (3, 17, -1))
                report((3, 2, 0), (3, 17, 0))
            if frame == 20:
                assert fsm.model == prev
                report((3, 17, -1))
                report((3, 17, 0))
            if frame == 25:
                assert fsm.model == model_name
                tap("l3")
            if frame == 30:
                assert "free" in hud
                handle.cam.azimuth, handle.cam.distance = 75., 5.
            if frame == 40:
                saved["q"] = data.qpos.copy()
                report((3, 5, 255))
            if frame == 44:
                assert not pad.motion
                report((3, 16, 1))
                report((3, 16, 0))
            if frame == 48:
                assert pad.motion and "#101" in hud
                report((3, 16, -1))
                report((3, 16, 0))
            if frame == 52:
                assert "#100" in hud
                report((3, 2, 255))
            if frame == 55:
                report((3, 2, 0), (3, 5, 0))
            if 41 <= frame and not seen:
                assert abs(data.time - saved["time"] - .02) < 1e-7
                assert abs(handle.cam.azimuth - 75.) < .001
                assert abs(handle.cam.distance - 5.) < .001
                if fsm.motion is not None and fsm.state != "ANYMOTION":
                    assert not pad.motion and fsm.state == "F160WALK" and fsm.model == model_name
                    assert fsm.motion.passed and fsm.motion.requested == "Q2Q_jump"
                    assert np.linalg.norm(data.qpos[:2] - saved["q"][:2]) > .001
                    saved["landed"] = data.qpos.copy()
                    seen.append(frame)
                    assert not np.any(fsm.stick)
            saved["time"] = data.time
            if seen:
                elapsed = frame - seen[0]
                if elapsed == 4:
                    assert not pad.motion and fsm.state == "F160WALK"
                    np.testing.assert_allclose(data.qpos[:2], saved["landed"][:2], atol=.03)
                    assert "free" in hud and ("H3D 2250" if h3d else "D05") in hud and "HOLD" in hud
                    report((3, 1, 0))
                if elapsed == 8:
                    assert fsm.last_cmd[0] > 0 and fsm.post_motion_gains is None
                    assert not pad.motion and fsm.model == model_name
                    report((3, 1, 127))
                if elapsed == 10:
                    tap("r3", (3, 5, 255))
                if elapsed == 14:
                    assert pad.motion
                    report((3, 5, 0))
                    tap("l3")
                if elapsed == 18:
                    assert "follow" in hud
                    np.testing.assert_allclose(handle.cam.lookat, fsm.sim.root_xyz())
                    tap("r1")
                if elapsed == 22:
                    assert fsm.lane == "lab" and not pad.motion and fsm.state == "READY"
                    tap("r3", (3, 5, 255))
                if elapsed == 26:
                    assert pad.motion
                    report((3, 5, 0))
                    report((3, 2, 255), (3, 17, -1))
                    report((3, 2, 0), (3, 17, 0))
                if elapsed == 31:
                    assert not pad.motion and fsm.model == prev and "follow" in hud
                    handle.close()
            assert frame < 600, (frame, hud)

        handle.sync = tick
        handle.set_texts = record
        return handle

    pad.start()
    try:
        with patch.object(mujoco.viewer, "launch_passive", launch):
            U._gui_session(fsm, args, pad)
        assert len(windows) == 1 and seen and pad._open_events == 1
        assert len(list(Path(logs.name).glob("pad*.csv"))) == 1
        with (Path(logs.name) / "pad.csv").open() as log:
            rows = list(csv.DictReader(log))
        assert any(r["state"] == "ANYMOTION" and r["motion_clip"] == "Q2Q_jump" for r in rows)
        assert any(r["pad_actions"] == "lane_next" for r in rows)
        assert any(r["prev_state"] == "ANYMOTION" and r["state"] == "F160WALK"
                   and r["motion_menu"] == "0" for r in rows)
        assert not any(r["pad_actions"] == "return" for r in rows)
    finally:
        logs.cleanup()
        pad.stop()
        os.close(write_fd)
        os.close(read_fd)
    assert pad.fd is None and not pad._thread.is_alive()
    print("PASS", model_name, "one viewer/model/data/CSV, 3 menu cycles, #100 auto return and stick walk without Start, camera, L1/R1, weights, one reader", flush=True)
    time.sleep(.4)


if __name__ == "__main__":
    main()
