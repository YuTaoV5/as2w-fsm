"""DualSense clip selection shared by the live FSM viewer and read-only pad monitor."""

import time

import mujoco
import numpy as np


class MotionPicker:
    def __init__(self, root):
        self.root = root
        self.selected = 100
        self.names = []
        self.families = []
        self.groups = []
        self.shown_until = 0.0
        self.visible = False

    def _load(self):
        if not self.names:
            from anymotion_fsm import catalog

            clips = catalog(self.root)["clips"]
            self.names = list(clips)
            self.families = [v["family"] for v in clips.values()]
            self.groups = list(dict.fromkeys(self.families))

    def title(self):
        self._load()
        i = self.selected - 1
        return f"#{self.selected:03d}  {self.names[i]}  [{self.families[i]}]"

    def resolve(self, actions):
        # Controls with priority suppress all simultaneous skill requests.
        for priority in ("passive", "reset", "stop"):
            if priority in actions:
                self.shown_until = 0.0
                return [priority]
        result = []
        for action in actions:
            if not action.startswith(("am_", "AM/")):
                result.append(action)
                continue
            self._load()
            if action in ("am_prev", "am_next"):
                step = 1 if action == "am_next" else -1
                self.selected = 1 + (self.selected - 1 + step) % len(self.names)
            elif action in ("am_family_prev", "am_family_next"):
                step = 1 if action == "am_family_next" else -1
                current = self.groups.index(self.families[self.selected - 1])
                group = self.groups[(current + step) % len(self.groups)]
                self.selected = 1 + self.families.index(group)
            elif action.startswith("AM/"):
                self.selected = int(action[3:])
                result.append(action)
            elif action == "am_play":
                result.append(f"AM/{self.selected}")
            elif action != "am_preview":
                raise ValueError(action)
            self.shown_until = time.monotonic() + 3.0
            print(f"[pad] {self.title()}   Hold R2, pull L2 to play", flush=True)
        return result

    def draw(self, win, position, held, fsm):
        # The passive 3.2 viewer has no text overlay API. Its user scene is
        # render-only and owned exclusively by this picker in as2w_fsm.
        show = held or time.monotonic() < self.shown_until
        if not show and not self.visible:
            return
        with win.lock():
            scene = win.user_scn
            if scene is None:
                return
            if show:
                g = scene.geoms[0]
                mujoco.mjv_initGeom(
                    g,
                    mujoco.mjtGeom.mjGEOM_LABEL,
                    np.zeros(3),
                    np.asarray(position) + [0, 0, 0.54],
                    np.eye(3).ravel(),
                    np.array([1.0, 1.0, 1.0, 1.0], dtype=np.float32),
                )
                hint = "busy" if fsm.am_arm or fsm.name == "ANYMOTION" else "R2 + L2 play"
                g.label = f"{self.title()}   {hint}"
            scene.ngeom = int(show)
            self.visible = show
