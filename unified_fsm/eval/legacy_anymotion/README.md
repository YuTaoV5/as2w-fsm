# legacy AS2-W integration: AnyMotion + v449/F160 合一模型 (2026-12-28, SIM_ONLY)

- New FSM entry flags (`unified_fsm.py` / `run.sh`, forwards remaining args to old `as2w_fsm`):
  - `--legacy-as2w`: old AS2-W viewer: `2`=v449 合一模型, `v`/`R3`=F160 合一模型 (`8` stand), AnyMotion menu (`Y`+number+`Enter`; DualSense hold `R2`+D-pad left/right select action / up/down family + `L2` confirm or `R3` confirm; `R2+□100 △82 ○70 L1 103 R1 94`; `L3` preview).
  - `--anymotion-menu`: old viewer, AnyMotion picker directly.
  - `--anymotion 100,94,82`: old FSM headless sequence.
  - `--list-anymotion`: 104 clips.
  - old FSM auto-located: `AS2W_LEGACY_DIR` → `unified_fsm/..` → `/home/robot/as2w_fsm`.
- Why legacy mode: AnyMotion release v010 & old v449/F160 must run on the old AS2-W 1.25 ms Euler+pyramidal torque plant (`anymotion_fsm.LiveMotion` asserts it; validated there: yaw0 99/104 strict, six-yaw 589/624 strict, moving 39/42; see old FSM `eval/anymotion_live_20261227/`). New FSM's normal F160-native plant (5 ms implicitfast/elliptic position actuators) is different; normal new-FSM mode is untouched.
- `test_unified_fsm_95_ok_2_fail.log`: **95 OK / 2 FAIL** (2 known F160 lab+10°/flightB stairs, not relaxed; +2 new legacy wrapper reports OK):
  - `--list-anymotion` 104 clips; `--anymotion 100` → `[AnyMotion] Q2Q_jump -> FACTORY_STAND pass=True` rc0.
  - `--legacy-as2w --headless --no-gamepad --script "FLATWALK:2.0,FACTORY_STAND:0.5"` → `v449-L28-D6` → FS rc0; `F160WALK:2.0,...` → `v453-F160` → FS rc0.
- `new_list_am.log`, `new_am100.log`, `new_legacy_v449.log`, `new_legacy_f160.log`: wrapper probes.
- `new_legacy_viewer.log`, `new_am_menu.log`: Xvfb viewer dispatch smoke: old FSM window starts with AnyMotion Y/R2 hints & v449/F160 keys; killed by 20 s timeout (rc 124), no Traceback.
- Old FSM AnyMotion live changes/assets committed together: `as2w_fsm.py`, `anymotion_fsm.py`, `anymotion_pad.py`, `tools/anymotion_core.py`, `assets/anymotion/{release_v010.onnx (31 MB),release_v010.json,reference_v010.sha256,LICENSE.AnyMotion,...}`, `eval/anymotion_live_20261227/`, `eval/dualsense*_20261228/`, `tests/test_anymotion_*.py`.
- P3: old FSM `/home/robot/as2w_fsm` has AnyMotion assets (104 reference); new FSM normal GUI PID 424897 (HIM test, default w3l_2000) stays running; legacy mode is a separate window/process. **SIM_ONLY; AnyMotion/old S8/old v449/F160 not real-robot cleared.**
