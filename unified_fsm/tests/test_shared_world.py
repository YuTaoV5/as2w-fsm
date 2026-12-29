"""SIM_ONLY. Check one host over recovery, motion and weight changes without reset."""
import numpy as np
from check_motion_catalog import UnifiedFSM, physics


def test_in_place():
    f = UnifiedFSM(lane="flat")
    m, d = f.sim.model, f.sim.data
    options = physics(m)

    def advance():
        before = d.time
        f.step((0, 0, 0))
        assert f.sim.data is d and f.sim.model is m and d.time >= before
        assert physics(m) == options
        assert not np.any(d.qfrc_applied)

    f.handle_key("0")
    for _ in range(110):
        advance()
    f.handle_key("u")
    assert f.state == "GETUP"
    now = d.time
    for _ in range(1050):
        advance()
        if f.state != "GETUP":
            break
    assert f.state == "FACTORY_STAND" and d.time > now
    print("Shared V12 return", d.time, d.qpos[:3], flush=True)
    start = d.qpos.copy()
    f.start_motion(100)
    np.testing.assert_array_equal(d.qpos, start)
    for _ in range(700):
        advance()
        if f.state != "ANYMOTION":
            break
    assert f.state == "F160WALK" and f.model == "him_p9500_d05" and f.motion.passed
    assert f.motion.m is m and f.motion.d is d
    after = d.qpos.copy()
    assert f.handle_pad_action("weight_prev")
    assert f.model == "him_p9500_d04"
    np.testing.assert_array_equal(d.qpos, after)
    for _ in range(50):
        advance()
    assert f.state == "F160WALK"
    f.start_motion(100)
    for _ in range(100):
        advance()
        if f.motion.phase == "track":
            break
    assert f.motion.phase == "track"
    f.handle_pad_action("passive")
    advance()
    assert f.state == "PASSIVE"
    print("PASS V12 -> AnyMotion -> weight -> AnyMotion -> Select, same model/data", flush=True)


if __name__ == "__main__":
    test_in_place()
