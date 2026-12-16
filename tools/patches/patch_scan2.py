"""Remove the 0.4 s first-press latch; make R a full reset."""
import pathlib

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

# 1) drop the latch: a tap stops within one 0.1 s scan window
s = s.replace("    latch_until = [0.0]   # first press latch (key-repeat delay)\n", "")
import re
s = re.sub(r"; latch_until\[0\] = time\.time\(\) \+ 0\.4", "", s)
old = ("            # 0.1 s key scan; the first press gets a 0.4 s latch so the terminal\n"
       "            # key-repeat delay (500 ms) does not drop the command mid-hold\n"
       "            if (time.time() - last_move[0] > 0.1\n"
       "                    and time.time() > latch_until[0]):\n"
       "                v.update(vx=0.0, vy=0.0, wz=0.0)")
new = ("            # 0.1 s key scan: no new key inside the window -> release\n"
       "            if time.time() - last_move[0] > 0.1:\n"
       "                v.update(vx=0.0, vy=0.0, wz=0.0)")
assert old in s, "scan block not found"
s = s.replace(old, new)

# 2) R: full reset (sim state + FSM back to the official stand)
old_reset = """            if req["reset"]:
                req["reset"] = False
                fsm.sim.reset()
                print("[key] reset", flush=True)"""
new_reset = """            if req["reset"]:
                req["reset"] = False
                fsm.sim.reset()
                fsm.switch("FACTORY_STAND", _direct=True)
                print("[key] reset -> FACTORY_STAND", flush=True)"""
assert old_reset in s, "reset block not found"
s = s.replace(old_reset, new_reset)

p.write_text(s, encoding="utf-8")
print("patched: latch removed, R = full reset")
