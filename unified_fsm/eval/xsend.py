"""Send real X11 key events to the MuJoCo viewer window via XTest (no extra packages)."""
import ctypes, ctypes.util, sys, time

key = sys.argv[1] if len(sys.argv) > 1 else "c"
wid = int(sys.argv[2], 16) if len(sys.argv) > 2 else None
count = int(sys.argv[3]) if len(sys.argv) > 3 else 1
interval = float(sys.argv[4]) if len(sys.argv) > 4 else 0.12
x11 = ctypes.CDLL("libX11.so.6")
xtst = ctypes.CDLL("libXtst.so.6")
x11.XOpenDisplay.restype = ctypes.c_void_p
x11.XStringToKeysym.restype = ctypes.c_ulong
x11.XKeysymToKeycode.restype = ctypes.c_uint
x11.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
d = x11.XOpenDisplay(b":1")
assert d, "no display"
if wid:
    x11.XRaiseWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
    x11.XSetInputFocus.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_ulong]
    x11.XRaiseWindow(d, wid)
    x11.XSetInputFocus(d, wid, 2, 0)
    x11.XFlush(d)
    time.sleep(0.2)
ks = x11.XStringToKeysym(key.encode())
kc = x11.XKeysymToKeycode(d, ks)
print("key=%r keysym=%d keycode=%d count=%d interval=%.2f" % (key, ks, kc, count, interval), flush=True)
for _ in range(count):
    xtst.XTestFakeKeyEvent(d, kc, 1, 0)
    xtst.XTestFakeKeyEvent(d, kc, 0, 0)
    x11.XFlush(d)
    time.sleep(interval)
print("sent", flush=True)
