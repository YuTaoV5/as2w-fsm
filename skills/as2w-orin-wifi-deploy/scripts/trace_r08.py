"""Read one local r08 JSONL trace. Separate motion transitions from session closure."""
import argparse
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path
import sys

from r08_snapshot import PROFILES


def unique(items):
    obj = dict(items)
    if len(obj) != len(items):
        raise ValueError("duplicate field")
    return obj


def finite(s):
    x = float(s)
    if not math.isfinite(x):
        raise ValueError("nonfinite value")
    return x


def brief(row, keys):
    return {k:row[k] for k in keys.split() if k in row}


def summarize(file):
    digest = sha256()
    events = Counter()
    warnings, bad, clips, reloads, faults = [], [], [], [], []
    last_state = last_key = stamp = prone_ns = revision = closed = active = None
    last_event = None
    zero_bytes = 0
    goal = ["AM_PREPARE","AM_TRACK","AM_RETURN","AM_RECOVER","SETTLE","STAND"]
    with file.open("rb") as stream:
        for i, line in enumerate(stream,1):
            digest.update(line)
            if b"\0" in line:
                zero_bytes += line.count(b"\0")
                line = line.split(b"\0",1)[0]
                if not line.strip():
                    continue
            try:
                row = json.loads(line,object_pairs_hook=unique,parse_float=finite,parse_constant=finite)
                if not isinstance(row,dict) or not isinstance(row.get("event"),str):
                    raise ValueError("missing event")
                tag, ns = row["event"],row["ns"]
                if type(ns) is not int or ns < 0:
                    raise ValueError("missing clock")
            except (ValueError, UnicodeError, KeyError):
                bad.append(i)
                active = None
                continue
            if stamp is not None and ns < stamp:
                warnings.append("nonmonotonic_ns")
            stamp, last_event = ns, tag
            events[tag] += 1
            if tag == "REVISION":
                if revision is not None or i != 1:
                    raise ValueError("mixed sessions; supply one trace")
                revision = row.get("runtime_sha256")
            if isinstance(row.get("state"),str):
                last_state = row["state"]
            if tag == "KEY":
                last_key = brief(row,"ns keys")
            if tag == "AM7_SELECT":
                if type(row.get("clip")) is not int:
                    raise ValueError("invalid selected clip")
                active = dict(clip=row["clip"],ns=ns,phases=[],returned_to_stand=False)
                clips.append(active)
            if tag == "FSM" and active is not None:
                states = active["phases"]
                if row.get("state") != goal[len(states)]:
                    warnings.append("incomplete_or_unexpected_AM7_sequence")
                    active = None
                else:
                    states.append(row["state"])
                    if states == goal:
                        active["returned_to_stand"] = True
                        active = None
            if tag == "AM7_REPRONE_DONE":
                prone_ns = ns
            if tag == "AM7_RELOAD":
                delta = (ns-prone_ns)/1e6 if prone_ns is not None else None
                reloads.append(dict(clip=row.get("clip"),reprone_to_reload_ms=delta,
                                    refresh_seen=False))
                prone_ns = None
            if tag == "AM7_RELOAD_FEEDBACK" and reloads:
                reloads[-1].update(refresh_seen=True,feedback_age_ms=row.get("age_ms"))
            if tag in ("HARD_STOP","ABORT","TTL_FAIL"):
                faults.append(brief(row,"event ns state why state_age_ms last_send_ms max_tick_gap_ms"))
                active = None
            if tag == "TX_CLOSED":
                closed = brief(row,"state sent skipped fault gap_peak_ms log_dropped rc_lost_frames rc_reconnects")
    if not events:
        raise ValueError("no valid trace events")
    version = next((name for name,(_,_,pins) in PROFILES.items() if pins[0]==revision),None)
    if version is None:
        warnings.append("unrecognized_or_missing_revision")
    if not closed or events["TX_CLOSED"] != 1:
        warnings.append("missing_or_ambiguous_TX_CLOSED")
    elif closed.get("fault") or closed.get("log_dropped"):
        warnings.append("writer_fault_or_dropped_logs")
    if zero_bytes or bad:
        warnings.append("damaged_or_padded_input")
    if any(not c["returned_to_stand"] for c in clips):
        warnings.append("incomplete_motion")
    if any(not r["refresh_seen"] for r in reloads):
        warnings.append("reload_without_observed_refresh")
    if events["RC_LOST"] > events["RC_RECONNECT"]:
        warnings.append("unmatched_rc_loss")
    if faults:
        warnings.append("stop_or_fault_recorded")
    return dict(scope="HISTORICAL_EVENTS_ONLY",motion_authorized=False,sha256=digest.hexdigest(),
                revision=revision,profile=version,clips=clips,reloads=reloads,last_key=last_key,
                last_state=last_state,last_event=last_event,counts=events,tx_closed=closed,
                faults=faults,nul_bytes=zero_bytes,invalid_lines=bad[:20],invalid_count=len(bad),
                warnings=sorted(set(warnings)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace",type=Path)
    args = parser.parse_args()
    try:
        data = summarize(args.trace)
        print(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False))
        return 3 if data["warnings"] else 0
    except (OSError,ValueError,TypeError) as exc:
        print(json.dumps(dict(scope="INVALID",reason=str(exc)[:200],motion_authorized=False)))
        return 2


if __name__ == "__main__":
    sys.exit(main())
