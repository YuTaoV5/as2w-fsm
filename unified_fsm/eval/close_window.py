"""Close a MuJoCo/GLFW window politely via WM_DELETE_WINDOW (X11 ctypes; no xdotool needed)."""
import ctypes, sys, time

wid = int(sys.argv[1], 16)
x11 = ctypes.CDLL("libX11.so.6")
x11.XOpenDisplay.restype = ctypes.c_void_p
x11.XInternAtom.restype = ctypes.c_ulong
x11.XInternAtom.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]


class XClientMessageEvent(ctypes.Structure):
    _fields_ = [("type", ctypes.c_int), ("serial", ctypes.c_ulong), ("send_event", ctypes.c_int),
                ("display", ctypes.c_void_p), ("window", ctypes.c_ulong), ("message_type", ctypes.c_ulong),
                ("format", ctypes.c_int), ("data", ctypes.c_long * 5)]


class XEvent(ctypes.Union):
    _fields_ = [("type", ctypes.c_int), ("xclient", XClientMessageEvent), ("pad", ctypes.c_long * 24)]


d = x11.XOpenDisplay(b":1")
assert d, "no display"
proto = x11.XInternAtom(d, b"WM_PROTOCOLS", 0)
wm_del = x11.XInternAtom(d, b"WM_DELETE_WINDOW", 0)
ev = XEvent()
ev.xclient.type = 33  # ClientMessage
ev.xclient.window = wid
ev.xclient.message_type = proto
ev.xclient.format = 32
ev.xclient.data[0] = wm_del
ev.xclient.data[1] = 0
x11.XSendEvent.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_long, ctypes.POINTER(XEvent)]
x11.XSendEvent(d, wid, 0, 0, ctypes.byref(ev))
x11.XFlush(d)
print("sent WM_DELETE_WINDOW to 0x%x" % wid, flush=True)
time.sleep(0.3)
