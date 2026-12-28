"""Synthetic Linux reports, no uinput and no real devices. Optional Xvfb viewer."""

import contextlib
import csv
import io
import sys
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import as2w_fsm as A
from anymotion_pad import MotionPicker


def report(pad, *events):
    for event in events:
        pad._event(*event)
    pad._event(0, 0, 0)


def button(name):
    return 1, A.Gamepad.BTN[name], 1


def hat(pad, x, y):
    report(pad, (3, 16, x), (3, 17, y))
    report(pad, (3, 16, 0), (3, 17, 0))


def check():
    p = A.Gamepad(verbose=False)
    menu = MotionPicker(ROOT)

    def take():
        return menu.resolve(p.take_actions())

    assert menu.selected == 100
    for name, act in p.BTN_ACTION.items():
        report(p, button(name))
        assert take() == [act]
    for pos, act in p.DPAD_ACTION.items():
        hat(p, *pos)
        assert take() == [act]
    assert p.command() is None
    report(p, (3, 1, 0))
    assert p.command() == (1.2, 0.0, 0.0)
    report(p, (3, 2, 255))
    assert p.command() == (0.48, 0.0, 0.0)
    assert p.command(motion_busy=True) is None and p.command() is None
    report(p, (3, 1, 127), (3, 2, 0))
    assert p.command() is None
    report(p, (3, 1, 0))
    assert p.command() == (1.2, 0.0, 0.0)
    report(p, (3, 1, 127))
    print("unmodified controls, stick centering, L2 and neutral latch OK")

    # EV_KEY precedes the modifier in this report.
    report(p, button("r1"), (3, 5, 230))
    assert take() == ["AM/94"]
    for name, i in (("circle", 70), ("l1", 103), ("triangle", 82), ("square", 100)):
        report(p, button(name))
        assert take() == ["AM/" + str(i)]
    report(p, (3, 5, 155), button("l3"))
    assert take() == [] and menu.selected == 100
    with contextlib.redirect_stdout(io.StringIO()):
        seen = set()
        for _ in range(104):
            hat(p, 1, 0)
            assert take() == []
            seen.add(menu.selected)
            report(p, button("r3"))
            assert take() == [f"AM/{menu.selected}"]
        assert seen == set(range(1, 105)) and menu.selected == 100
        for _ in range(104):
            hat(p, -1, 0)
            assert take() == []
        assert menu.selected == 100
        families = set()
        for _ in range(5):
            hat(p, 0, 1)
            assert take() == []
            families.add(menu.families[menu.selected - 1])
        assert families == {"pitch", "jump", "twist", "transition", "roll"}
        hat(p, 0, -1)
        assert take() == [] and menu.families[menu.selected - 1] == "pitch"
    print("all 104 selections and confirmations, five families and shortcuts OK")

    with patch.object(A.time, "monotonic", return_value=10.0) as now:
        report(p, (3, 16, 1))
        assert p.take_actions() == ["am_next"]
        now.return_value += 0.3
        assert p.take_actions() == []
        now.return_value += 0.2
        assert p.take_actions() == ["am_next"]
        report(p, button("r3"))
        assert p.take_actions() == ["am_play"]
        now.return_value += 1
        assert p.take_actions() == []
        report(p, (3, 16, 0))
    print("hold repeats navigation only OK")

    report(p, (3, 5, 0), (3, 2, 0))
    report(p, (3, 2, 255))
    report(p, (3, 5, 255))
    assert take() == []  # L2 fine drive already held
    report(p, (3, 2, 0), (3, 5, 0))
    report(p, (3, 2, 255), (3, 5, 255))
    assert take() == []  # both pressed together
    for _ in range(2):
        report(p, (3, 2, 0))
        report(p, (3, 2, 100))
        assert take() == []
        report(p, (3, 2, 210))
        report(p, (3, 2, 255))
        report(p, (3, 2, 170))
        report(p, (3, 2, 240))
        assert take() == [f"AM/{menu.selected}"]
    report(p, (3, 2, 0))
    report(p, (3, 2, 255), button("cross"))
    assert take() == ["stop"]
    report(p, (3, 2, 0))
    print("R2 then L2, one shot, reverse order, simultaneous press and stop OK")

    for priority, expected in (
        ("cross", "stop"),
        ("ps", "stop"),
        ("select", "passive"),
        ("start", "reset"),
    ):
        report(p, button("r1"), button(priority), button("square"))
        assert take() == [expected]
    report(p, (3, 5, 60), button("l1"))
    assert take() == []
    report(p, (3, 5, 0))
    report(p, button("r3"))
    assert take() == ["f160walk"]
    report(p, (3, 16, 1), (3, 17, -1))
    report(p, (3, 16, 0))
    report(p, (3, 17, 0))
    assert take() == []
    report(p, button("r1"), (0, 3, 0), button("r3"))
    assert take() == ["stop"]
    report(p, (3, 5, 255), button("r1"))
    p._disconnect()
    assert take() == ["stop"] and not p.axes and not p.r2
    print("priority, partial trigger, diagonal, dropped report, disconnect OK")


def viewer(log):
    import mujoco.viewer as v

    launch = v.launch_passive
    pad = A.Gamepad(verbose=False)
    labels = []

    def wrapped(*args, **kwargs):
        win = launch(*args, **kwargs)

        class Probe:
            n = 0

            def __getattr__(self, k):
                return getattr(win, k)

            def is_running(self):
                self.n += 1
                if self.n == 5:
                    report(pad, (3, 5, 255))
                if self.n == 10:
                    hat(pad, 1, 0)
                if self.n == 15:
                    hat(pad, -1, 0)
                if self.n == 20:
                    report(pad, (3, 2, 255))
                if self.n == 24:
                    report(pad, (3, 5, 0), (3, 2, 0))
                if self.n in (8, 13, 18):
                    with win.lock():
                        assert win.user_scn.ngeom == 1
                        labels.append(win.user_scn.geoms[0].label)
                return self.n <= 375 and win.is_running()

        return Probe()

    with patch.object(v, "launch_passive", wrapped), patch.object(
        A, "Gamepad", return_value=pad
    ), patch.object(pad, "start"), patch.object(sys, "argv", ["as2w_fsm.py", "--log", log]):
        A.main()
    with open(log) as f:
        rows = list(csv.DictReader(f))
    states = {r["state"] for r in rows}
    assert [s[:4] for s in labels] == ["#100", "#101", "#100"], labels
    assert all(r["state"] == "FACTORY_STAND" for r in rows[:19])
    assert states == {"FACTORY_STAND", "ANYMOTION"} and rows[-1]["state"] == "FACTORY_STAND"
    print("viewer", labels, "R2 then L2 -> ANYMOTION -> FACTORY_STAND OK")


if __name__ == "__main__":
    check()
    if "--viewer" in sys.argv:
        viewer(sys.argv[-1])
