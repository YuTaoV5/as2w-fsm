"""Shared GUI camera, independent of either simulation's control loop."""
import math
import time

VIEW_CHASE = dict(ahead=0.75, zoff=0.10, dist=3.6, elev=-27.0, tau=0.09)
VIEW_MODES = ("chase", "free", "follow")


def chase_camera_state(base, yaw, yaw_s=None, dt=0.02):
    """Pure helper (no sim/world state): chase-camera params for robot base (x,y,z) & body yaw (rad).
    MuJoCo free-camera azimuth: az=0 puts the camera at -x looking +x (behind a yaw=0 robot),
    so azimuth = degrees(robot yaw) == camera sits behind the robot and looks along its heading.
    yaw_s is smoothed on the circle (shortest angle) with time constant tau; lookat is placed
    ahead of the robot (+forward*ahead, +zoff) so the robot body sits below center with space for the rear wheels."""
    if yaw_s is None:
        yaw_s = float(yaw)
    dy = math.atan2(math.sin(yaw - yaw_s), math.cos(yaw - yaw_s))
    yaw_s = float(yaw_s + dy * min(1.0, max(0.0, float(dt)) / VIEW_CHASE["tau"]))
    look = (float(base[0]) + VIEW_CHASE["ahead"] * math.cos(yaw_s),
            float(base[1]) + VIEW_CHASE["ahead"] * math.sin(yaw_s),
            float(base[2]) + VIEW_CHASE["zoff"])
    return dict(azimuth=math.degrees(yaw_s), elevation=VIEW_CHASE["elev"], distance=VIEW_CHASE["dist"],
                lookat=look, yaw_s=yaw_s)


class Camera:
    def __init__(self, mode):
        self.mode = mode
        self.orbit = (135., -20., 4.2)
        self.reset()

    def reset(self):
        self.yaw_s = None
        self.last = None

    def toggle(self):
        self.mode = VIEW_MODES[(VIEW_MODES.index(self.mode) + 1) % len(VIEW_MODES)]
        self.reset()
        print(f"[view] -> {self.mode}", flush=True)

    def update(self, cam, base, yaw):
        now = time.monotonic()
        dt = now - self.last if self.last is not None else 0.0
        if self.mode == "chase":
            cs = chase_camera_state(base, yaw, self.yaw_s, dt)
            self.yaw_s = cs["yaw_s"]
            cam.azimuth, cam.elevation, cam.distance = cs["azimuth"], cs["elevation"], cs["distance"]
            cam.lookat[:] = cs["lookat"]
        elif self.mode == "follow":
            cam.azimuth, cam.elevation, cam.distance = 315., -18., 3.2
            cam.lookat[:] = base
        else:
            if self.last is None:
                cam.azimuth, cam.elevation, cam.distance = self.orbit
            self.orbit = cam.azimuth, cam.elevation, cam.distance
            cam.lookat[:] = (base[0], base[1], base[2] + 0.15)
        self.last = now
