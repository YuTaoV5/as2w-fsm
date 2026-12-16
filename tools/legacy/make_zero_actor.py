import numpy as np
d = np.load("/home/robot/as2w_fsm/stunt_scan/run5_1050.npz")
np.savez("/home/robot/as2w_fsm/stunt_scan/zero.npz", **{k: np.zeros_like(v) for k, v in d.items()})
print("zero.npz written", list(d.keys()))
