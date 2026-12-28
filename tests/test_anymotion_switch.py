"""Run as a script. Optional --viewer uses an isolated Xvfb display and a synthetic key callback."""

import csv
import sys
from pathlib import Path

from test_anymotion_live import A, build, tick, mujoco, np


def check():
    sim, fsm = build()
    for token in ("AM/0", "AM/105", "AM/bad", "ANYMOTION"):
        try:
            fsm.request(token)
        except ValueError:
            pass
        else:
            raise AssertionError(token)
    assert not fsm.am_arm
    pad = A.Gamepad(verbose=False)
    pad.axes[pad.AX_RZ] = 255
    for b in ("square", "triangle", "circle", "l1", "r1", "select", "cross", "r3"):
        pad._emit(b, pad.BTN_ACTION[b])
    assert pad.take_actions() == [
        "AM/100",
        "AM/82",
        "AM/70",
        "AM/103",
        "AM/94",
        "passive",
        "stop",
        "am_play",
    ]
    fsm.request("AM/100")
    am = fsm.skills["ANYMOTION"]
    assert am.meta["vlim"][am.meta["vel"]].tolist() == [98.47] * 4
    assert am.order.tolist() == [0, 1, 2, 12, 3, 4, 5, 13, 6, 7, 8, 14, 9, 10, 11, 15]
    fsm.request("FACTORY_STAND")
    assert am.outcome == "CANCELLED" and not fsm.am_arm
    print("bad id, mapping, limits, gamepad and disarm OK")

    def snapshot():
        m = sim.model
        return [
            getattr(m, "actuator_" + key).copy()
            for key in ("gainprm", "biasprm", "biastype", "ctrllimited", "forcelimited", "forcerange")
        ] + [
            np.array(
                [
                    m.opt.timestep,
                    m.opt.integrator,
                    m.opt.iterations,
                    m.opt.ls_iterations,
                    m.opt.tolerance,
                ]
            )
        ]

    base = snapshot()
    fsm.request("AM/Q2Q_jump")
    for _ in range(85):
        tick(sim, fsm)
        assert all(np.array_equal(a, b) for a, b in zip(base, snapshot()))
    assert am.phase == "track"
    try:
        fsm.request("AM/1")
    except ValueError:
        pass
    else:
        raise AssertionError("reentry")
    fsm.request("BACKFLIP")
    assert fsm.name == "ANYMOTION" and fsm.flip_arm is None
    fsm.request("PASSIVE")
    tick(sim, fsm)
    assert fsm.name == "PASSIVE" and not sim.am_active and am.outcome == "INTERRUPTED"
    print("reentry, cancellation and restore OK")
    sim, fsm = build()
    fsm.request("AM/100")
    for _ in range(80):
        tick(sim, fsm)
    orig = mujoco.mj_step

    def fault(*args):
        raise RuntimeError("injected")

    try:
        mujoco.mj_step = fault
        tick(sim, fsm)
    except RuntimeError as exc:
        assert str(exc) == "injected"
    finally:
        mujoco.mj_step = orig
    assert fsm.name == "PASSIVE" and not sim.am_active
    assert all(np.array_equal(a, b) for a, b in zip(base, snapshot()))
    print("substep exception restore OK")


def viewer_probe(log):
    import mujoco.viewer as viewer

    orig = viewer.launch_passive

    def wrapped(*args, **kwargs):
        key = kwargs["key_callback"]
        win = orig(*args, **kwargs)

        class Probe:
            def __getattr__(self, k):
                return getattr(win, k)

            def is_running(self):
                self.n = getattr(self, "n", 0) + 1
                if 10 <= self.n <= 14:
                    key([89, 49, 48, 48, 257][self.n - 10])
                return self.n <= 370 and win.is_running()

        return Probe()

    viewer.launch_passive = wrapped
    sys.argv = ["as2w_fsm.py", "--no-gamepad", "--log", log]
    A.main()
    with Path(log).open() as f:
        states = [r["state"] for r in csv.DictReader(f)]
    assert "ANYMOTION" in states and states[-1] == "FACTORY_STAND" and "PASSIVE" not in states
    print("viewer Y100 Enter idle -> ANYMOTION -> FACTORY_STAND OK")


if __name__ == "__main__":
    check()
    if "--viewer" in sys.argv:
        viewer_probe(sys.argv[-1])
