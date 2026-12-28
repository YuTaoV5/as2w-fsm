> **ARCHIVED / 已替换（2026-12-28）**：新 FSM 起身已换成 `AS2W_RL_v12_SIM rc2`（见 `../docs/v12-getup-20261228.md`、`v12_getup.py`、`rc2_v12/`、`eval/v12_getup/`）。本文件与 `s8_getup.py`/`s8_fast_drive.py`/`getup.hpp` 仅作 S8 历史记录，不再被 FSM GETUP 调用；`verify_adapt.py` → `verify_adapt_s8_legacy.py`。

# S8 fast candidate integration (S8_live_audit/fast) — SIM_ONLY, 验收未通过

Replaces the getup logic of **new `unified_fsm`** (F160 plant) with the handoff `S8_live_audit/fast` candidate:
`fast.hpp` SHA256 `6bb0684d2d578b176c520adab541571b29095e42dc1be66c102ccbcb9a84c247`
(generated from original `getup.hpp` `2c1b443e…` by `fast/build.py`; original kept as `getup_s8_2c1b443e.hpp`).
The old `as2w_fsm` still uses the original `getup.hpp` (`2c1b443e…`); this integration targets the new FSM only.

## What the candidate is

`S8_live_audit/fast` (see `eval/s8_fast_live_audit/NOTES.md`, `README.md`, `measurements.csv`, `main.log`, ...):
- **Fast S8**: hip fold ±0.18 (stand ±0.15), rate 1.60→1.75 rad/s, FOLD time 1.6→0.88 s, RISE 2.0→1.16 s, CAPTURE t>=0.82→0.42 + ramp `(t-.12)/.29`, SOFTEN 1.2→0.56 s; FOLD yielding window t<0.72; SOFTEN/HOLD replan guard `omega>.42 || wv>1.3 || v>.85 || up<.975 → CONFIRM`.
- **Local drive model `drive.py`** (ported to `s8_fast_drive.py`): 800 Hz local feedback loop; torque cap `[30,30,40]*4+[4]*4` Nm; slew `[1.5]*12+[.35]*4` Nm/substep; reference slew 1.75 rad/s (0.0021875 rad/substep); joint-limit push-away zones; wheel damping `-.55*v`; knee unload term (max 14 Nm, +1 Nm/step); fault latches `invalid / speed (>6 leg, >15 wheel) / power (sum(tau*v)>300 for 8 substeps) / oscillation (>=5 sign flips in 64 substeps) / limit`.
- **matrix.py logistics**: initial knee-unload window (≤200 ms; bypass S8 outer tick, target = current q with knees `lo+.16`, kp=100/kd=5; unload enabled when knee margin <0.035 rad), static-load compensation (CONFIRM offset `clip(target-q,±.04)` applied in SOFTEN/HOLD scaled by `200/kp-1`), and a latency queue (validated at **8–10 ms nominal** delay + feedback 2 steps + ±1 step jitter; see handoff).
- **S8_live_audit results (handoff)**: main **165/165**, unseen **42/42** functional HOLD2s; extra 350N short push 6/6, continuous push 0/6; boundary 450/550N short push 7/12; extended only 1/6; max knee overrun main 0.00987 rad; **验收未通过 (README)**; no real robot. `verify.py` on P3 handoff: main 165, unseen 42, base 4/6, extra 6/12, boundary 7/12, extended 1/6.

## Hip parameter (important)

- Handoff `matrix.py` / `s8_f160_bench.py` validated the candidate with **`Ctrl(hip=0.15)`**. `fast.hpp` `Controller(double hip=.15)` default; fold hip targets are hardcoded ±0.18.
- New FSM integration keeps the previous F160 adapt value: **`S8Getup(hip=0.10)` / `stand_pose(0.10)`** (see `unified_fsm.py`). All FSM numbers below (READY/PASSIVE/27 roll combos/natural falls) are at hip=0.10; they are not equivalent to the handoff hip=0.15 numbers. Deployment side must confirm the target value and revalidate.

## What was ported into new `unified_fsm`

`S8_fast_drive.py` + `_step_getup`:
- **READY / settled belly / fast-path entries**: fast.hpp 50 Hz `Output{target,kp,kd}` executed only by `s8_fast_drive.py` (never fast.hpp's own `torque()`); knee **unload window** (≤160 substeps) + **static-load compensation** as matrix.py; F160 plant unchanged (only dt 1.25 ms and F160 actuators bypassed via qfrc, restored on leave).
- **Back/side or still-moving entries** (guard fall): existing `f160_roll.py` pre-conditioning (BRAKE→GATHER→BRACE_F0/F1/F2→CENTER_F) + the S8 phases that follow use fast.hpp core with `f160_ref` and fast.hpp's old `torque()` limiter/clamp (this is what recovered roll 60–180° in the prior adapt). FastDrive is **not** applied there: its strict limit latch tripped at the Roll→S8 handoff (fast CAPTURE from the Roll pose transiently exceeded limits by >0.02 rad). This hybrid is deliberate; see `_step_getup` docstring.
- **No artificial latency queue** added to FSM: FSM sim has zero control latency. The handoff's 8–10 ms latency queue stayed in `eval/s8_fast_live_audit/matrix.py`; the FSM numbers below are zero-latency and are not a substitute for its latency-queue validation. Porting the queue to FSM was not done.
- `s8_fast_drive` initial envelope: if the entry pose already exceeds a limit (settled stairs fall / belly knee penetration), allow the existing overrun envelope (entry ± .002, tolerance .02 for that path) and latch beyond it; this prevents a step-0 `limit` fault from a pre-existing overrun while still reporting `over`. Initial envelope is auto-enabled only when `q` at first Drive step is already outside limits.
- Default model remains **ctrl_200**; S8 getup unchanged in keys (`u`, `8/O` from PASSIVE, guard auto after 1.2 s settle); old `as2w_fsm` untouched.

## Independent results on P3 (new FSM, F160 plant, zero-latency FSM sim)

- **README/belly**: READY→`u`: CAPTURE(0.42)→CONFIRM(1.0)→SOFTEN(1.56)→HOLD→FS; `peak .167, speed 1.39, over 0, clip 0, steps 2832`. PASSIVE 2.2 s→`u`: `UNLOAD(2.22)→CAPTURE(2.3)→FOLD(2.7)→RISE(3.58)→CONFIRM(4.74)→SOFTEN(5.18)→HOLD(5.74)→FS`; `peak .221, speed 1.74, over .00814, clip 0, unload True`. (old base: READY HOLD 2.6 s / PASSIVE 8.26 s)
- **Manual roll 60–180°** (`fast_probe_falls.log`): **5/5** → FS (e.g. roll 60: `BRAKE>GATHER>BRACE_F0>BRACE_F1>BRACE_F2>CENTER_F>CAPTURE>FOLD>RISE>CONFIRM>SOFTEN>HOLD`; z .417; peak .566, speed 3.51, over .0012, clip 0; roll 150 over .00382 max).
- **Auto roll+pitch 27/27** (`fast_verify_adapt_27.log`): `CANCEL OK`; all 27 `RESULT` ok (FS + 1 s hold, enter=1); peak .5717, leg speed 3.73 rad/s, wheel speed ~3.18, over max .00210 rad, clip 0.
- **Natural falls auto** (`fast_probe_auto.log`):
  - ctrl_200 flat full W+turn 0.8, fall t=1.32 → auto: `BRAKE>GATHER>BRACE_F0..F2>CENTER_F>CAPTURE>FOLD>RISE>CONFIRM>SOFTEN>HOLD` → FS z .417; `peak .548, speed 3.40, over 0, clip 0`.
  - v454 lab full W stairs, fall t=2.96 → auto (fast+Drive path): `CAPTURE>FOLD>BRACE>CENTER>RISE>CONFIRM>SOFTEN>HOLD` → FS z .444, up 1.0; `peak .5, speed 5.70 rad/s, wheel 5.18, over .00323, clip 618, unload False` (min_up −.63). This is a **new** path vs old adapt (which used CAPTURE→FOLD→BRACE→CENTER→RISE with old core); speed 5.70 > candidate's 3.26 handoff main max, below Drive speed latch 6.0 rad/s; still not hardware safety.
- **Full test suite**: **86 OK / 0 FAIL** (`eval/s8_getup_new_fsm/...` / `fast_unified_test_86.log`), including +3 auto tests (roll150+pitch25 auto; natural two falls auto; 0-cancel + manual roll180), static audit passes.
- **Handoff package verify** on P3 `/home/robot/s8_fast_YWq9`: main 165/165, unseen 42/42, base 4/6, extra 6/12, boundary 7/12, extended 1/6 (same logs as shipped). These are the candidate's own latency-queue runs; **验收未通过**.

## Boundary / warnings (must read)

- **SIM_ONLY, 验收未通过, 不得真机**: the candidate README says so; the drive protections are a **simulation model** (no current loop, bus delay, packet loss, sensor filter, or hardware write); `fast.hpp`'s `torque()` still contains old torque logic — the fast path uses only Output + FastDrive; the Roll path deliberately uses the old torque limiter (recovered 27/27 in prior adapt). No real-robot clearance.
- **Not the full matrix.py log**: FSM sim is zero-latency; the candidate was validated at 8–10 ms nominal delay with a latency queue; that queue and its protection-domain assumptions are not inserted here.
- **High-energy outcomes remain**: extra continuous push 0/6, extended 1/6, boundary short push 7/12; FSM lab fall auto had speed 5.70 rad/s / clip 618 / over .00323 rad; not a safety proof. Wide/live fall incident is not directly re-run here (no joint-angle record in old CSV); fast candidate is the response, but full live replay / bench validation is still needed.
- **Old `as2w_fsm`** S8 (base core, old AS2W plant) is unchanged; only new `unified_fsm` uses fast.
- Prior `f160_roll` 27/27 results in `eval/.../f160_adapt/` are the old base-core adapt; with fast now `fast_verify_adapt_27.log` shows 27/27 again.

## Files

- `getup.hpp` = fast.hpp (`6bb0684d…`); `getup_s8_2c1b443e.hpp` = original base (kept); `s8_getup.py` wrapper (rebuild libs8.so; old `torques()` kept only for Roll path), `s8_capi.cpp` (f160_ref), `build_s8.sh`; `s8_fast_drive.py`; `unified_fsm.py`.
- Evidence: `eval/s8_fast_live_audit/` (handoff tgz, NOTES/README, logs, measurements, drive.py/matrix.py/build.py/fast.hpp); `eval/s8_getup_new_fsm/fast_probe_*.log`, `fast_verify_adapt_27.log`, `fast_unified_test_86.log`; P3 GUI log `logs/gui_20261224_205459.csv` (PID 1144789) and `eval/p3_gui_unified.log`.
