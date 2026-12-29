"""SIM_ONLY. In-place handoff and fresh inputs after AnyMotion."""
import numpy as np
from check_motion_catalog import UnifiedFSM
from gamepad import Gamepad
from anymotion_single import MotionMenu


def run():
    pad = Gamepad(verbose=False)
    pad._process_events([(3, 5, 255)])
    pad._process_events([(3, 2, 255)])
    assert pad.take_actions() == ["am_play"]
    pad._process_events([(3, 2, 254), (3, 1, 0)])
    assert not pad.take_actions()
    pad.set_motion(False)
    pad._process_events([(3, 2, 0), (3, 5, 0)])
    assert pad.command() is None
    pad._process_events([(3, 1, 127)])
    assert pad.command() is None
    pad._process_events([(3, 1, 0)])
    assert pad.command()[0] > 1

    f = UnifiedFSM(lane="spawn")
    for policy, clip, lane, expected in [
        (None, 100, "spawn", "him_p9500_d05"),
        ("him_p9500_d05", 98, "spawn", "him_p9500_d05"),
        ("him_p9500_d04", 100, "flat", "him_p9500_d04"),
        ("f160", 100, "flat", "him_p9500_d04"),
        ("v454", 100, "flat", "v454"),
    ]:
        f.reset_lane(lane)
        if policy:
            assert f._enter_walk(policy)
            for _ in range(50):
                f.step((0, 0, 0))
        f.start_motion(clip)
        for _ in range(800):
            f.step()
            if f.state != "ANYMOTION":
                break
        assert f.motion.passed and f.model == expected and f.lane == lane
        assert f.state in ("FLATWALK", "F160WALK") and not np.any(f.stick)
        end = f.sim.root_xyz()
        for _ in range(100):
            t = f.step()
            assert t["cmd"] == [0., 0., 0.] and t["upright"] > .98
        drift = np.linalg.norm((f.sim.root_xyz() - end)[:2])
        print("RETURN", policy, clip, f.model, f.state, "drift_2s", float(drift), flush=True)
        assert drift < .01 and f.gain_kind == "stand"
        assert t["policy_id"] == "factory-stand-post-motion-r1"
        gains = f.post_motion_gains
        assert gains == ("v454" if expected == "v454" else "f160")
        assert f.step((0, .2, 0))["cmd"][1] > 0.
        assert f.post_motion_gains is None and f.gain_kind == gains
    f.reset_lane("flat")
    f.start_motion(3)
    while f.state == "ANYMOTION":
        f.step()
    assert not f.motion.passed and f.state == "FACTORY_STAND"
    for _ in range(25):
        f.step()
    assert f.state == "FACTORY_STAND"
    f = UnifiedFSM(lane="flat")
    menu = MotionMenu()
    origin = f.sim.data
    for act, expected in (("AM/98", 98), ("am_play", 98), ("AM/100", 100), ("am_play", 100)):
        menu.action(act, f)
        assert f.state == "ANYMOTION" and f.motion.requested == menu.names[expected - 1]
        for _ in range(950):
            f.step()
            if f.state != "ANYMOTION":
                break
        assert f.motion.passed and f.post_motion_gains and f.sim.data is origin
        print("REPEAT", act, f.motion.requested, f.state, f.model, f.sim.data.time)
        f.step((0., 0., -.3))
        assert f.last_cmd[2] < 0 and f.post_motion_gains is None
    print("PASS direct trigger, auto return, input re-arm, F160 fallback, failed clip hold")


if __name__ == "__main__":
    run()
