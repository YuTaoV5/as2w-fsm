"""0.1 s key scan with a short latch on the first press (covers key-repeat delay)."""
import pathlib

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

# latch state
s = s.replace("    last_move = [0.0]\n",
              "    last_move = [0.0]\n    latch_until = [0.0]   # first press latch (key-repeat delay)\n", 1)

# every movement key press refreshes both timestamps
for k in ("w", "s", "a", "d", "q", "e"):
    s = s.replace('            v["vx"] = 0.8; last_move[0] = time.time()',
                  '            v["vx"] = 0.8; last_move[0] = time.time(); latch_until[0] = time.time() + 0.4')
    s = s.replace('            v["vx"] = -0.6; last_move[0] = time.time()',
                  '            v["vx"] = -0.6; last_move[0] = time.time(); latch_until[0] = time.time() + 0.4')
    s = s.replace('            v["vy"] = 0.4; last_move[0] = time.time()',
                  '            v["vy"] = 0.4; last_move[0] = time.time(); latch_until[0] = time.time() + 0.4')
    s = s.replace('            v["vy"] = -0.4; last_move[0] = time.time()',
                  '            v["vy"] = -0.4; last_move[0] = time.time(); latch_until[0] = time.time() + 0.4')
    s = s.replace('            v["wz"] = 0.8; last_move[0] = time.time()',
                  '            v["wz"] = 0.8; last_move[0] = time.time(); latch_until[0] = time.time() + 0.4')
    s = s.replace('            v["wz"] = -0.8; last_move[0] = time.time()',
                  '            v["wz"] = -0.8; last_move[0] = time.time(); latch_until[0] = time.time() + 0.4')

# scan rule: stop only when both the 0.1 s window and the latch have expired
old = "            if time.time() - last_move[0] > 0.1:   # 0.1 s key scan: release -> stop\n                v.update(vx=0.0, vy=0.0, wz=0.0)"
new = ("            # 0.1 s key scan; the first press gets a 0.4 s latch so the terminal\n"
       "            # key-repeat delay (500 ms) does not drop the command mid-hold\n"
       "            if (time.time() - last_move[0] > 0.1\n"
       "                    and time.time() > latch_until[0]):\n"
       "                v.update(vx=0.0, vy=0.0, wz=0.0)")
assert old in s
s = s.replace(old, new)

p.write_text(s, encoding="utf-8")

# faster key repeat delay
r = pathlib.Path("/home/robot/as2w_fsm/run.sh")
rs = r.read_text(encoding="utf-8")
rs = rs.replace("xset r rate 30 30", "xset r rate 200 30")
r.write_text(rs, encoding="utf-8")
print("patched: latch + repeat delay 200ms")
