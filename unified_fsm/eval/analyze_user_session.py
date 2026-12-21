"""Analyze the user gamepad session CSV (2026-12-21 22:00-22:03, v454 / spawn / chase).
Usage: python analyze_user_session.py [path/to/p3_gui_user_gamepad_session_2200.csv]
"""
import csv, collections, sys, os

P = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                      "p3_gui_user_gamepad_session_2200.csv")
rows = list(csv.DictReader(open(P, encoding="utf-8")))
print("rows %d  wall %s -> %s" % (len(rows), rows[0]["wall_time"], rows[-1]["wall_time"]))
print("states", collections.Counter((r["model"], r["state"]) for r in rows))
print("pad_connected", collections.Counter(r["pad_connected"] for r in rows), "view", collections.Counter(r["view_mode"] for r in rows),
      "lanes", collections.Counter(r["lane"] for r in rows))
print("pad_actions", collections.Counter(a for r in rows for a in r["pad_actions"].split(";") if a) or "NONE (sticks only)")
print("router_up", collections.Counter(r["router_up"] for r in rows))


def fnum(r, k):
    try:
        return float(r[k])
    except Exception:
        return None


walk = [i for i, r in enumerate(rows) if r["state"] == "FLATWALK"]
segs = []; s = walk[0]; pr = walk[0]
for k in walk[1:]:
    if k != pr + 1:
        segs.append((s, pr)); s = k
    pr = k
segs.append((s, pr))
for si, (a, b) in enumerate(segs, 1):
    print("\n=== attempt %d: idx %d..%d  wall %s..%s  %.1f s ===" % (si, a, b, rows[a]["wall_time"], rows[b]["wall_time"], float(rows[b]["sim_t"]) - float(rows[a]["sim_t"])))
    for k in ("x", "y", "z", "yaw", "upright", "tilt", "pad_vx", "pad_vy", "pad_wz", "cmd_vx", "cmd_vy", "cmd_wz"):
        v = [float(rows[j][k]) for j in range(a, b + 1) if rows[j][k] not in ("", None)]
        if v:
            print("  %-7s min=%+8.3f max=%+8.3f median=%+8.3f last=%+8.3f" % (k, min(v), max(v), sorted(v)[len(v) // 2], v[-1]))
    # up=1 episodes
    ep = []; s = None
    for j in range(a, b + 1):
        u = int(rows[j]["router_up"])
        if u and s is None:
            s = j
        if not u and s is not None:
            ep.append((s, j - 1)); s = None
    if s is not None:
        ep.append((s, b))
    for (x, y) in ep:
        xs = [float(rows[j]["x"]) for j in range(x, y + 1)]; ys = [float(rows[j]["y"]) for j in range(x, y + 1)]; zs = [float(rows[j]["z"]) for j in range(x, y + 1)]
        print("  up=1 %s..%s (x %+.2f..%+.2f, y %+.2f..%+.2f, zmax %.2f)" % (rows[x]["sim_t"], rows[y]["sim_t"], min(xs), max(xs), min(ys), max(ys), max(zs)))
    hit = next((j for j in range(a, b + 1) if float(rows[j]["upright"]) < 0.53), None)
    if hit:
        r = rows[hit]; prev = rows[hit - 1]
        print("  FALL: t=%s (%.2f s after walk start) pos=(%s,%s,%s) yaw=%s upright %s->%s tilt %s->%s router_up=%s" % (
            r["sim_t"], float(r["sim_t"]) - float(rows[a]["sim_t"]), r["x"], r["y"], r["z"], r["yaw"], prev["upright"], r["upright"], prev["tilt"], r["tilt"], r["router_up"]))
    else:
        print("  no fall")
    for th in (0.95, 0.9, 0.8):
        h = next((j for j in range(a, b + 1) if float(rows[j]["upright"]) < th), None)
        if h is not None:
            r = rows[h]
            print("  first upright<%.2f: t=%s (%.1f s) pos=(%s,%s,%s) tilt=%s pad=(%s,%s,%s) router_up=%s" % (
                th, r["sim_t"], float(r["sim_t"]) - float(rows[a]["sim_t"]), r["x"], r["y"], r["z"], r["tilt"], r["pad_vx"], r["pad_vy"], r["pad_wz"], r["router_up"]))
            break
