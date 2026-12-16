#!/usr/bin/env python3
"""Virtual DualSense-like gamepad via /dev/uinput + scripted demo (for testing
as2w_fsm gamepad support without a human pressing buttons).

    sudo python3 pad_sim.py [--name "AS2W Virtual Pad"] [--hold SECS]

Prints the created /dev/input/eventN (also written to /tmp/pad_sim.dev) and
plays a ~30 s script: forward -> stop -> strafe right -> turn right ->
forward+R2 boost -> forward+L2 fine -> X stop -> O stand -> [] walk -> forward
-> D-pad up (jump) -> L1 (spin) -> Start (reset).

The FSM auto-detects it by name ("pad") when the physical DualSense is absent,
or pass --gamepad-dev /dev/input/eventN explicitly.
Needs root for /dev/uinput; the created node gets a uaccess ACL for the seat
user (robot), so the FSM running as robot can read it.
"""
import argparse
import fcntl
import glob
import os
import struct
import sys
import time

UI_SET_EVBIT = 0x40045564
UI_SET_KEYBIT = 0x40045565
UI_SET_ABSBIT = 0x40045567
UI_DEV_SETUP = 0x405C5503
UI_ABS_SETUP = 0x401C5504
UI_DEV_CREATE = 0x5501
UI_DEV_DESTROY = 0x5502
EV_SYN, EV_KEY, EV_ABS = 0, 1, 3
EV_FMT = "<qqHHi"

ABS = [0, 1, 2, 3, 4, 5, 16, 17]
BTNS = [0x130, 0x131, 0x133, 0x134, 0x136, 0x137, 0x138, 0x139,
        0x13A, 0x13B, 0x13C, 0x13D, 0x13E]
# initial value, min, max (DualSense evdev ranges)
AXINFO = {0: (128, 0, 255), 1: (127, 0, 255), 2: (0, 0, 255), 3: (128, 0, 255),
          4: (127, 0, 255), 5: (0, 0, 255), 16: (0, -1, 1), 17: (0, -1, 1)}
# 8-bit "XY" mapping used by as2w_fsm.Gamepad
X, Y, Z, RX, RY, RZ, HATX, HATY = 0, 1, 2, 3, 4, 5, 16, 17
BTN_SOUTH, BTN_EAST, BTN_NORTH, BTN_WEST = 0x130, 0x131, 0x133, 0x134
BTN_TL, BTN_TR, BTN_START = 0x136, 0x137, 0x13B
BTN_THUMBL, BTN_THUMBR = 0x13D, 0x13E


def ev(fd, typ, code, val):
    os.write(fd, struct.pack(EV_FMT, 0, 0, typ, code, val))


def syn(fd):
    os.write(fd, struct.pack(EV_FMT, 0, 0, EV_SYN, 0, 0))


def set_abs(fd, code, val):
    ev(fd, EV_ABS, code, val)
    syn(fd)


def press(fd, code, val=1):
    ev(fd, EV_KEY, code, val)
    syn(fd)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="AS2W Virtual Pad")
    ap.add_argument("--pre", type=float, default=0.0,
                    help="idle seconds before the scripted sequence (wait for the FSM to start)")
    ap.add_argument("--hold", type=float, default=2.0,
                    help="seconds to keep the device alive after the script")
    args = ap.parse_args()

    fd = os.open("/dev/uinput", os.O_WRONLY | os.O_NONBLOCK)
    for e in (EV_KEY, EV_ABS):
        fcntl.ioctl(fd, UI_SET_EVBIT, e)
    for b in BTNS:
        fcntl.ioctl(fd, UI_SET_KEYBIT, b)
    for a in ABS:
        fcntl.ioctl(fd, UI_SET_ABSBIT, a)
    for a in ABS:
        val, mi, ma = AXINFO[a]
        fcntl.ioctl(fd, UI_ABS_SETUP, struct.pack("HHiiiiii", a, 0, val, mi, ma, 0, 0, 0))
    # uinput_setup: struct input_id id (8 B) + char name[80] + u32 ff_effects_max
    # BUS_USB, Sony 054c, DualSense 0ce6
    setup = struct.pack("HHHH80sI", 0x03, 0x054C, 0x0CE6, 0x0100, args.name.encode()[:79], 0)
    fcntl.ioctl(fd, UI_DEV_SETUP, setup)
    fcntl.ioctl(fd, UI_DEV_CREATE)
    time.sleep(0.8)

    path = None
    for p in sorted(glob.glob("/dev/input/event*")):
        try:
            f = os.open(p, os.O_RDONLY | os.O_NONBLOCK)
            nm = fcntl.ioctl(f, 0x81004506, b"\0" *256).split(b"\0")[0].decode("utf-8", "replace")
            os.close(f)
            if nm == args.name:
                path = p
                break
        except OSError:
            pass
    print("DEVICE=%s" % (path or "?"), flush=True)
    if path:
        for f in (os.path.join(os.path.dirname(os.path.abspath(__file__)), "pad_sim.dev"),
                  "/tmp/pad_sim.dev"):
            try:
                open(f, "w").write(path)
            except OSError:
                pass

    try:
        if args.pre > 0:
            print("[pad_sim] pre-idle %.1f s" % args.pre, flush=True)
            time.sleep(args.pre)
        print("[pad_sim] settle 1.0 s", flush=True)
        time.sleep(1.0)
        print("[pad_sim] forward 0.8 s (full stick -> vx 1.2)", flush=True)
        set_abs(fd, Y, 0); time.sleep(0.8); set_abs(fd, Y, 127); time.sleep(1.2)
        print("[pad_sim] strafe right 0.8 s (vy -0.4)", flush=True)
        set_abs(fd, X, 255); time.sleep(0.8); set_abs(fd, X, 128); time.sleep(0.8)
        print("[pad_sim] turn right 0.6 s (wz -0.8)", flush=True)
        set_abs(fd, RX, 255); time.sleep(0.6); set_abs(fd, RX, 128); time.sleep(0.8)
        print("[pad_sim] forward 0.5 s (full stick -> vx 1.2)", flush=True)
        set_abs(fd, Y, 0); time.sleep(0.5); set_abs(fd, Y, 127); time.sleep(0.8)
        print("[pad_sim] reverse + L2 fine 0.8 s (vx -0.32)", flush=True)
        set_abs(fd, Y, 255); set_abs(fd, Z, 255); time.sleep(0.8)
        set_abs(fd, Z, 0); set_abs(fd, Y, 127); time.sleep(0.8)
        print("[pad_sim] X stop -> O stand", flush=True)
        press(fd, BTN_SOUTH, 1); time.sleep(0.15); press(fd, BTN_SOUTH, 0); time.sleep(0.4)
        press(fd, BTN_EAST, 1); time.sleep(0.15); press(fd, BTN_EAST, 0); time.sleep(1.2)
        print("[pad_sim] [] walk (no stick) 0.8 s; forward 0.4 s (vx 1.2); stop", flush=True)
        press(fd, BTN_WEST, 1); time.sleep(0.15); press(fd, BTN_WEST, 0); time.sleep(0.8)
        set_abs(fd, Y, 0); time.sleep(0.4); set_abs(fd, Y, 127); time.sleep(1.0)
        print("[pad_sim] D-pad up -> jump trick", flush=True)
        set_abs(fd, HATY, -1); time.sleep(0.15); set_abs(fd, HATY, 0); time.sleep(3.2)
        print("[pad_sim] L1 -> sideflip (moves ~1.4 m to its left)", flush=True)
        press(fd, BTN_TL, 1); time.sleep(0.15); press(fd, BTN_TL, 0); time.sleep(3.2)
        print("[pad_sim] Start -> reset (back to origin before the backflip)", flush=True)
        press(fd, BTN_START, 1); time.sleep(0.15); press(fd, BTN_START, 0); time.sleep(1.3)
        print("[pad_sim] R1 -> backflip", flush=True)
        press(fd, BTN_TR, 1); time.sleep(0.15); press(fd, BTN_TR, 0); time.sleep(2.8)
        print("[pad_sim] L3/R3 -> no-op (should do nothing)", flush=True)
        press(fd, BTN_THUMBL, 1); time.sleep(0.12); press(fd, BTN_THUMBL, 0); time.sleep(0.25)
        press(fd, BTN_THUMBR, 1); time.sleep(0.12); press(fd, BTN_THUMBR, 0); time.sleep(0.8)
        print("[pad_sim] Start -> reset", flush=True)
        press(fd, BTN_START, 1); time.sleep(0.15); press(fd, BTN_START, 0); time.sleep(1.0)
        print("[pad_sim] hold %.1f s then exit" % args.hold, flush=True)
        time.sleep(args.hold)
    finally:
        try:
            fcntl.ioctl(fd, UI_DEV_DESTROY)
        except OSError:
            pass
        os.close(fd)
        print("[pad_sim] done", flush=True)


if __name__ == "__main__":
    main()
