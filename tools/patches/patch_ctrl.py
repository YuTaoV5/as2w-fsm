"""Fix stutter (no state re-entry) and remove the time-based auto-return."""
import pathlib

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

# 1) never re-enter the state we are already in
s = s.replace(
    """        # debounce repeated key presses
        if name == self.name and self.state_t < 0.5:
            return""",
    """        # already in that state: never re-enter (re-entering resets the command
        # shaper to 0 and makes the motion stutter)
        if name == self.name:
            return""")

# 2) remember whether the walk was actually commanded this visit
s = s.replace(
    """        self.getup_cool = 0.0
        self.switch(start)""",
    """        self.getup_cool = 0.0
        self.walk_moved = False
        self.switch(start)""")
s = s.replace(
    """        self.name = name
        self.state_t = 0.0
        self.cmd[:] = 0.0""",
    """        self.name = name
        self.state_t = 0.0
        self.walk_moved = False
        self.cmd[:] = 0.0""")

# 3) zero-speed -> official stand only AFTER the robot actually moved
old = """            # after pressing 2 wait 1.8 s for a command before treating zero as "stop"
            if self.state_t < 0.6:
                self.zero_t = 0.0
            elif (float(np.abs(cmd).max()) < 0.01
                  and float(np.linalg.norm(self.sim.data.qvel[3:6])) < 0.4):
                self.zero_t += CTRL_DT
            else:
                self.zero_t = 0.0
            if self.zero_t > 0.1:
                nxt = "FACTORY_STAND\""""
new = """            if float(np.abs(cmd).max()) > 0.02:
                self.walk_moved = True
            if not self.walk_moved:
                self.zero_t = 0.0       # pressing 2 alone keeps standing here
            elif float(np.abs(cmd).max()) < 0.01:
                self.zero_t += CTRL_DT
            else:
                self.zero_t = 0.0
            if self.zero_t > 0.3:
                nxt = "FACTORY_STAND\""""
assert old in s, "zero block not found"
s = s.replace(old, new)

p.write_text(s, encoding="utf-8")
print("patched: no re-entry + no time fallback")
