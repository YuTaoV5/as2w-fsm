"""Movement keys must not interrupt a trick/backflip/getup: only auto-walk from idle."""
import pathlib

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

old = 'req["state"] = "FLATWALK"'
new = ('req["state"] = "FLATWALK" if fsm.name == "FACTORY_STAND" else None')
# only replace inside the movement branches (all six use the same line)
n = s.count(old)
s = s.replace(old, new)

p.write_text(s, encoding="utf-8")
print("replaced", n, "movement auto-walk lines")
