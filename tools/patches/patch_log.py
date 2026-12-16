"""Record a motion log by default, and let a trick key re-enter TRICKS."""
import pathlib

p = pathlib.Path("/home/robot/as2w_fsm/as2w_fsm.py")
s = p.read_text(encoding="utf-8")

# 1) GUI: always start a motion log
s = s.replace(
    "    log = MotionLog(args.log, sim) if args.log else None\n\n    def toggle_log():",
    """    if args.log:
        log = MotionLog(args.log, sim)
    else:
        log = MotionLog(time.strftime("motion-%Y%m%d-%H%M%S.csv"), sim)
        print(f"[log] recording -> {log.path}", flush=True)

    def toggle_log():""")

# 2) a trick key while already in TRICKS switches the tape (force re-enter)
s = s.replace(
    """            if req["trick"]:
                tr, req["trick"] = req["trick"], None
                skills["TRICKS"].cfg["trick"] = tr
                print(f"[key] trick -> {tr}", flush=True)""",
    """            if req["trick"]:
                tr, req["trick"] = req["trick"], None
                skills["TRICKS"].cfg["trick"] = tr
                if fsm.name == "TRICKS":
                    fsm.skills["TRICKS"].enter()   # restart the tape in place
                print(f"[key] trick -> {tr}", flush=True)""")

p.write_text(s, encoding="utf-8")
print("patched: default motion log + trick re-enter")
