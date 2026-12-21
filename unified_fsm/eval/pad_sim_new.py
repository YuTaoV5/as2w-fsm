#!/usr/bin/env python3
"""Virtual DualSense-like pad (/dev/uinput) with a short script for the NEW unified_fsm.

Sequence (v454 default, lane spawn READY): left stick forward 2.0 s -> +turn right 0.6 s -> center
-> triangle (F160 direct) 1.0 s -> circle (stand) -> Start (reset READY) -> square (v454) -> forward 1.0 s
-> PS (camera toggle) -> cross (zero stick) -> circle (stand).  Used to validate gamepad+sim CSV logging.
Run as root:  echo 123456 | sudo -S python3 pad_sim_new.py --pre 6 --hold 1
"""
import argparse, fcntl, glob, os, struct, sys, time

UI_SET_EVBIT, UI_SET_KEYBIT, UI_SET_ABSBIT = 0x40045564, 0x40045565, 0x40045567
UI_DEV_SETUP, UI_ABS_SETUP, UI_DEV_CREATE, UI_DEV_DESTROY = 0x405C5503, 0x401C5504, 0x5501, 0x5502
EV_SYN, EV_KEY, EV_ABS = 0, 1, 3
EV_FMT = "<qqHHi"
ABS = [0, 1, 2, 3, 4, 5, 16, 17]
BTNS = [0x130, 0x131, 0x133, 0x134, 0x136, 0x137, 0x138, 0x139, 0x13A, 0x13B, 0x13C, 0x13D, 0x13E]
AXINFO = {0: (128, 0, 255), 1: (127, 0, 255), 2: (0, 0, 255), 3: (128, 0, 255), 4: (127, 0, 255), 5: (0, 0, 255), 16: (0, -1, 1), 17: (0, -1, 1)}
X, Y, Z, RX, RY, RZ, HATX, HATY = 0, 1, 2, 3, 4, 5, 16, 17
BTN_SOUTH, BTN_EAST, BTN_NORTH, BTN_WEST, BTN_TL, BTN_TR, BTN_START = 0x130, 0x131, 0x133, 0x134, 0x136, 0x137, 0x13B
BTN_PS = 0x13C


def ev(fd, typ, code, val):
    os.write(fd, struct.pack(EV_FMT, 0, 0, typ, code, val))


def syn(fd):
    os.write(fd, struct.pack(EV_FMT, 0, 0, EV_SYN, 0, 0))


def set_abs(fd, code, val):
    ev(fd, EV_ABS, code, val); syn(fd)


def press(fd, code, hold=0.12):
    ev(fd, EV_KEY, code, 1); syn(fd); time.sleep(hold); ev(fd, EV_KEY, code, 0); syn(fd)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="AS2W Virtual Pad")
    ap.add_argument("--pre", type=float, default=6.0, help="idle seconds before the script (wait for GUI)")
    ap.add_argument("--hold", type=float, default=1.0)
    a = ap.parse_args()
    fd = os.open("/dev/uinput", os.O_WRONLY | os.O_NONBLOCK)
    for e in (EV_KEY, EV_ABS):
        fcntl.ioctl(fd, UI_SET_EVBIT, e)
    for b in BTNS:
        fcntl.ioctl(fd, UI_SET_KEYBIT, b)
    for x in ABS:
        fcntl.ioctl(fd, UI_SET_ABSBIT, x)
    for x in ABS:
        val, mi, ma = AXINFO[x]
        fcntl.ioctl(fd, UI_ABS_SETUP, struct.pack("HHiiiiii", x, 0, val, mi, ma, 0, 0, 0))
    setup = struct.pack("HHHH80sI", 0x03, 0x054C, 0x0CE6, 0x0100, a.name.encode()[:79], 0)
    fcntl.ioctl(fd, UI_DEV_SETUP, setup)
    fcntl.ioctl(fd, UI_DEV_CREATE)
    time.sleep(0.8)
    path = None
    for p in sorted(glob.glob("/dev/input/event*")):
        try:
            f = os.open(p, os.O_RDONLY | os.O_NONBLOCK)
            nm = fcntl.ioctl(f, 0x81004506, b"\0" * 256).split(b"\0")[0].decode("utf-8", "replace")
            os.close(f)
            if nm == a.name:
                path = p; break
        except OSError:
            pass
    print("DEVICE=%s" % path, flush=True)
    open("/tmp/pad_sim_new.dev", "w").write(path or "")
    try:
        print("[vpad] pre-idle %.1f s" % a.pre, flush=True); time.sleep(a.pre)
        print("[vpad] forward 2.0 s (LY=0 -> pad vx +1.2 -> v454 cmd 0.6)", flush=True); set_abs(fd, Y, 0); time.sleep(2.0)
        print("[vpad] forward + turn right 0.6 s (RX=200)", flush=True); set_abs(fd, RX, 200); time.sleep(0.6); set_abs(fd, RX, 128); time.sleep(0.2)
        print("[vpad] release stick 0.4 s", flush=True); set_abs(fd, Y, 127); time.sleep(0.4)
        print("[vpad] triangle -> F160 direct (settle+creep 1.0 s)", flush=True); press(fd, BTN_NORTH); time.sleep(1.0)
        print("[vpad] circle -> FACTORY_STAND", flush=True); press(fd, BTN_EAST); time.sleep(0.9)
        print("[vpad] Start -> reset current lane READY", flush=True); press(fd, BTN_START); time.sleep(0.6)
        print("[vpad] square -> v454 walk; forward 1.0 s", flush=True); press(fd, BTN_WEST); time.sleep(0.5); set_abs(fd, Y, 0); time.sleep(1.0); set_abs(fd, Y, 127); time.sleep(0.4)
        print("[vpad] PS -> camera toggle (chase/free)", flush=True); press(fd, BTN_PS); time.sleep(0.4)
        print("[vpad] cross -> zero stick (v454 parks) 0.4 s; circle -> stand", flush=True); press(fd, BTN_SOUTH); time.sleep(0.5); press(fd, BTN_EAST); time.sleep(0.9)
        print("[vpad] hold %.1f s" % a.hold, flush=True); time.sleep(a.hold)
    finally:
        try:
            fcntl.ioctl(fd, UI_DEV_DESTROY)
        except Exception:
            pass
        os.close(fd)
        print("[vpad] done", flush=True)


if __name__ == "__main__":
    main()
