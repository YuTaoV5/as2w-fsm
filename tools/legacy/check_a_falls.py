"""Check A (m500 + frame-70 soft catch) for hidden fall+GETUP rescues over 20 seeds."""
import numpy as np
import as2w_fsm as A
import collect_sideflip_fail as C
import audit_sideflip_hold_variants as V

A.SideFlip = V.Hold70
V.Hold70.GATE = True
falls = 0
for s in range(20):
    rows, arr, states = C.run_trial(2950 + s, jitter=0.008, n_ticks=400)
    nf = sum(1 for x in states if str(x) in ("PASSIVE", "GETUP"))
    falls += int(nf > 0)
    print(s, str(states[-1]), "fall_ticks", nf, "final_up", round(float(arr[-1, 1]), 3), flush=True)
print("SEEDS_WITH_PASSIVE_OR_GETUP", falls, "/20")
