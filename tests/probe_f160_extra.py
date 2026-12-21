"""Extra F160 robustness checks in FSM world: short approaches, yaw/y offsets on wide/long/flightB."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np
from probe_f160_fsm import run

mode = "fsm"
print("=== short approaches (lab) ===")
for x0 in (0.55, 0.65, 0.75, 0.8):
    run(f"lab x0={x0:+.2f} y=-3 yaw=0", x0, -3.0, 0.0, 0.32, 0.60, 1.0, 0.30, 4, 0.60, 5.6, mode)
for deg in (10, -10):
    for x0 in (0.55, 0.75):
        run(f"lab x0={x0:+.2f} yaw={deg:+d}", x0, -3.0, np.deg2rad(deg), 0.32, 0.60, 1.0, 0.30, 4, 0.60, 5.6, mode)
print("=== flightB yaw / y offset ===")
for deg in (10, -10):
    run(f"flightB x0=-10.35 yaw={deg:+d}", -10.35, -2.0, np.deg2rad(deg), 0.32, 0.24, -9.35, 0.30, 3, 0.80, -5.4, mode)
for yo in (0.15, -0.15):
    run(f"flightB x0=-10.35 y={-2.0+yo:+.2f}", -10.35, -2.0 + yo, 0.0, 0.32, 0.24, -9.35, 0.30, 3, 0.80, -5.4, mode)
print("=== wide yaw / y offset ===")
for deg in (10, -10, 20, -20):
    run(f"wide x0=1.5 yaw={deg:+d}", 1.5, -10.2, np.deg2rad(deg), 0.32, 0.80, 2.5, 0.70, 5, 1.00, 9.6, mode)
for yo in (0.2, -0.2):
    run(f"wide x0=1.5 y={-10.2+yo:+.2f}", 1.5, -10.2 + yo, 0.0, 0.32, 0.80, 2.5, 0.70, 5, 1.00, 9.6, mode)
print("=== long yaw / y offset ===")
for deg in (10, -10, 20, -20):
    run(f"long x0=-5.2 yaw={deg:+d}", -5.2, -5.2, np.deg2rad(deg), 0.32, 1.35, -4.2, 0.30, 9, 0.80, 3.1, mode)
for yo in (0.2, -0.2):
    run(f"long x0=-5.2 y={-5.2+yo:+.2f}", -5.2, -5.2 + yo, 0.0, 0.32, 1.35, -4.2, 0.30, 9, 0.80, 3.1, mode)
