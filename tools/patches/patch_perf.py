"""Restore full locomotion envelope + shaper and key magnitudes."""
import pathlib
import re

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

# 1) contract command shaper
s = re.sub(r"self\.accel = np\.array\(\[[^\]]*\]\)", "self.accel = np.array([4.0, 3.0, 6.0])", s)
s = re.sub(r"self\.decel = np\.array\(\[[^\]]*\]\)", "self.decel = np.array([5.0, 3.0, 6.0])", s)

# 2) envelope: contract limits, no forced zero-crossing
s = s.replace(
    """        # measured safe envelope: vx -0.3..+0.35, vy +-0.3, wz +-0.6
        target[0] = float(np.clip(target[0], -0.3, 0.35))
        target[1] = float(np.clip(target[1], -0.3, 0.3))
        target[2] = float(np.clip(target[2], -0.6, 0.6))
        # direction reversal must pass through zero
        if target[0] * self.cmd[0] < 0 and abs(self.cmd[0]) > 0.02:
            target[0] = 0.0
""",
    """        # contract envelope (flatstep: vx 1.6 / vy 0.6 / wz 1.6)
        target[0] = float(np.clip(target[0], -0.8, 1.2))
        target[1] = float(np.clip(target[1], -0.6, 0.6))
        target[2] = float(np.clip(target[2], -1.2, 1.2))
""")

# 3) key magnitudes
s = s.replace('v["vx"] = 0.3; last_move[0]', 'v["vx"] = 0.8; last_move[0]')
s = s.replace('v["vx"] = -0.3; last_move[0]', 'v["vx"] = -0.6; last_move[0]')
s = s.replace('v["vy"] = 0.2; last_move[0]', 'v["vy"] = 0.4; last_move[0]')
s = s.replace('v["vy"] = -0.2; last_move[0]', 'v["vy"] = -0.4; last_move[0]')
s = s.replace('v["wz"] = 0.3; last_move[0]', 'v["wz"] = 0.8; last_move[0]')
s = s.replace('v["wz"] = -0.3; last_move[0]', 'v["wz"] = -0.8; last_move[0]')

# 4) hold-to-move timeout and the post-entry zero grace
s = s.replace("if time.time() - last_move[0] > 0.35:", "if time.time() - last_move[0] > 0.6:")
s = s.replace("if self.state_t < 1.8:", "if self.state_t < 0.6:")

p.write_text(s, encoding="utf-8")

checks = [
    "np.array([4.0, 3.0, 6.0])",
    "np.clip(target[0], -0.8, 1.2)",
    'v["vx"] = 0.8',
    "> 0.6:",
]
for c in checks:
    print(("OK  " if c in s else "MISS"), c)
