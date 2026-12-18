#!/usr/bin/env bash
# V66GLIDELAND_FSALL16_STAIR5_1216V3 bounded field session -- FIVE strategies in
# ONE binary (batch 1216_高起身_平地行走综合v3, deploy name
# v66glideland_fsall16_stair5_1216v3, tag 1216-flatstep5-v3, 2026-12-16).
#
# BASE (operator 2026-12-16): the accepted 1215 四合一 archive; strategies 1-4
# are BYTE-IDENTICAL to it; strategy 5 is the NEW delivery AS2W-v449-L28-D6-r1
# (motion_gate CLOSED, SIM_ONLY; raw graph, no heading assist).
# v3 operator changes: (1) L1 HOLD >= 1 s = FORCE entry (stand gate bypassed);
# (2) RELEASE -> wheels unstable/tilted: DIRECT ReturnStand 1.0 s (no wheel-
# stability gate); (3) test time UNLIMITED (chain / stand-hold / flatstep /
# stair caps default OFF).
#
# THE FIVE STRATEGIES AND THE KEY MAP (single source of truth):
#   A     = 四足站定: measured factory ai_stand_up tape, legs 200/4 held, wheels
#           0/0.5, factory pose (no 55/2 blend).                               [策略0]
#   start = 策略4 FLATSTEP v9 stepping, fsall16_kd1 (57 obs / 16 act, legs 55/2,
#           wheels 0/1, LY->vx / LX->vy / RX->wz, envelope 1.2 / 0.5 / 1.0
#           (2026-12-14 operator, vx narrowed to avoid leg strikes), cap OFF
#           by default in v3 (0 = unlimited; --flatstep-cap-seconds 30..600
#           re-enables, was 180 s in v1/v2)).
#           start AGAIN at zero speed = ReturnStand 2.5 s blend -> 四足站定.
#   B     = 策略1 Mode2 v6.4 LOW-PD rise 3000 (risev64m23000, 53/16, legs 25/0.8,
#           wheels 0/0.5, front action mask 12/13, ZERO command), preceded by the
#           0.5 s ReturnStand standard-stand pre-phase, <= 10 s; 1 s after the
#           reared stance settles the glide starts AUTOMATICALLY.
#   glide = 策略2 Mode2 glide V1.4-5000 + hand V2.0 + parking V1.1-U
#           (mode2glide5000): joystick |vx| window 0.30..0.80 m/s, |wz| <= 0.60;
#           hand entry is SHADOW, R2 (bit4 0x0010) rising edge with a centred
#           stick toggles Shadow<->Active (hand envelope +-0.50 / +-0.50).
#   Y     = 策略3 Mode2 land V1.3-5600 (landmode2) -> FixedStand 200/4 through a
#           0.4 s in-state ramp; Y again = FixSquat. Only at zero speed.
#   HOLD L1 = 策略5 v449 (L28/D6) UNIFIED WALKER (flat / stairs / slopes;
#           342 obs = 6x57 newest-first + memory 4 / 16 act, legs 55/2,
#           wheels 0/1, operator envelope 0.40 / 0.20 / 0.40, NO time cap by
#           default (kStairWalkCapSeconds=0; --stair-cap-seconds 5..30
#           re-enables), tilt stop upright<0.53 (gravity_z>-0.53), wheel target
#           cap +-8 rad/s; raw graph, no heading assist; motion_gate CLOSED,
#           hardware_enabled false).
#           *** ENTRY = HOLD L1 (>= 1 s), FORCE. *** From 四足站定 (FixedStand)
#           the stand gate (pose/quiet/sticks/hold) is BYPASSED: holding L1
#           enters StairWalk at once. From 策略4 行走 (FlatstepWalk) the
#           zero-speed gate first runs the 2.5 s ReturnStand blend to the
#           four-foot stand, then the pending handoff enters at once as long
#           as L1 is still held (releasing L1 cancels it).
#           This is NOT a mid-stride network switch: 57 vs 342 obs and the
#           v449 obs/reference contract (memory 4, newest-first) only exist
#           in the StairWalk state.
#           WHILE L1 IS HELD the model runs: LY -> vx (|vx|<=0.40), LX -> vy
#           (|vy|<=0.20), RX -> wz (|wz|<=0.40).
#           L1 is only READ in FixedStand and FlatstepWalk (no hot-switch from
#           Passive / FixStand / PolicyHandoff / PolicyRise / RearHold /
#           PolicyWalk / PolicyLand / LandHold / FixSquat / EmergencyDamping).
#           The hold request is consumed only when acted on: a hold started in
#           another state (or while 策略4 is still moving, deferred by the
#           zero-speed gate) fires at FixedStand / FlatstepWalk while L1 is
#           still held -- no release-and-re-press needed; releasing L1 cancels.
#   RELEASE L1 (or START) in 策略5:
#           * wheels still rolling (max|wheel dq| > 0.5 rad/s) OR body tilted
#             (upright < 0.85): DIRECT ReturnStand with a 1.0 s blend to the
#             fixed four-foot stand -- NO wheel-stability gate, NO stair-
#             controller "brake" on the stairs (v2 run: braking on the stairs
#             kept tipping the body until the fall detector fired).
#           * otherwise (wheels stable and upright): the stair brake ->
#             ReturnStand -> FixedStand; a stair brake that has not settled
#             within 1.0 s or tilts past 0.85 also bails out to the direct
#             1.0 s ReturnStand.
#           From the four-foot stand: start = 策略4.
#           (A re-enabled --stair-cap-seconds cap takes the same exit path.)
#   策略5 内 A / B 被忽略 (no hot-switch); Y = FixSquat, X = emergency.
#   X     = EmergencyDamping in any state. Ctrl+C is NOT a motion e-stop.
#
# PROTECTION: strategy 5 and the Brake it starts run on the stair-class table
# (kStairFieldSafety: leg dq 18/22, wheel dq 16/20, leg PD 70/80, target step
# .75/.95 and 18/24). Its WARN tier is LOG-ONLY -- an auto-brake in the middle of
# a climb is itself a fall; only the HARD tier EmergencyDampings, and START / X
# remain the operator's stops. Every other state keeps the 2026-11-25 B14000
# table verbatim (AS2W_POLICY_FLATSTEP is deliberately not defined).
#
# Same non-skippable sequence as every validated session:
#   1. preflight: publisher binary exists + offline-audit PASS + SHA record
#   2. DDS probe: LowState alive, mode_machine=2
#   3. control rights: factory (name=ai) -> prone -> ReleaseMode; or already
#      released -> continue
#   4. LowState 2s quality check (~1 kHz, 16-axis mode=0) + prone calf gate
#   5. local monitoring (low-capture 2ms + low-protection, niced)
#   6. launch the gated FIVE-STRATEGY publisher
#
# ZERO-SPEED GATES: stepping exits need |wheel dq| <= the gate value for 0.30 s
# with centred sticks; the glide's Y needs the same (with a 1 s hold-Y bypass).
#
# Usage: run_v66glideland_fsall16_stair5_1216v3_field_session.sh v66glideland-fsall16-stair5-1216v3 [monitor_seconds 0=unlimited (default) | 300..86400] [--rise-exit descend|x|squat] [--glide-exit-wheel-dq X] [--flatstep-exit-wheel-dq X]
#        run_v66glideland_fsall16_stair5_1216v3_field_session.sh v66glideland-fsall16-stair5-1216v3-dry-run [monitor_seconds]
# Motion requires per-session field consent per AGENTS.md; Ctrl+C is not a
# motion e-stop (X / physical e-stop is).
set -u

MODE=v66glideland-fsall16-stair5-1216v3
MONITOR_SECONDS=0   # 0 = unlimited (v3 operator: long stress test)
DRY_RUN=0
# The outdoor standard entry (run_outdoor_session.ps1) builds the mode from the
# deploy name = tools/run_<name>_field_session.sh minus the prefix/suffix, i.e.
# "v66glideland_fsall16_stair5_1216v3" (underscore), and appends "-dry-run"
# for the read-only pass.
# read-only pass. Normalise '_' -> '-' so both spellings select this session.
NORM=${1:-}
NORM=${NORM//_/-}
case "$NORM" in
    v66glideland-fsall16-stair5-1216v3) MODE=v66glideland-fsall16-stair5-1216v3 ;;
    v66glideland-fsall16-stair5-1216v3-dry-run) MODE=v66glideland-fsall16-stair5-1216v3; DRY_RUN=1 ;;
    dry-run) MODE=v66glideland-fsall16-stair5-1216v3; DRY_RUN=1 ;;
    *) echo "usage: $0 [v66glideland-fsall16-stair5-1216v3|v66glideland-fsall16-stair5-1216v3-dry-run|v66glideland_fsall16_stair5_1216v3|v66glideland_fsall16_stair5_1216v3-dry-run|dry-run] [monitor_seconds 300..7200, default 900] [--rise-exit descend|x|squat] [--glide-exit-wheel-dq X] [--flatstep-exit-wheel-dq X]" >&2; exit 2 ;;
esac
[[ $# -ge 2 && $2 =~ ^[0-9]+$ ]] && { MONITOR_SECONDS=$2; shift; }
shift $(( $# > 0 ? 1 : 0 ))
RISE_EXIT=descend
EXIT_GATE_ARGS=()
# STEPPING ENVELOPE (2026-11-27 field revision): NO CLI NARROWING BY DEFAULT
# (operator: "不要加限制"). The 0.10/0/0 first-flight default locked lateral and
# yaw off, so the robot could only creep forward/back. The stepping state now
# runs on the yaml envelope 0.8 / 0.45 / 0.8 (LX -> vy, RX -> wz live).
# --flatstep-vx/--flatstep-vy/--flatstep-wz still narrow explicitly if needed.
STEP_VX=1.2
STEP_VY=0.5
STEP_WZ=1.0
FLATSTEP_CAP=""
# 策略5 单次上限（秒）；空 = 用二进制编译默认 8 s；0 = 关闭上限（只靠 START/Y/X 结束）
STAIR_CAP=""
# 单周期链路上限（秒）；空 = 二进制默认 0（关，v3 无限制）；0 = 关闭（只靠 START/Y/X）
CHAIN_CAP=""
# 四足站定自趴超时（秒）；空 = 二进制默认 0（关，v3 无限制）；0.5..7200 可重开
STAND_HOLD=""
# v3：已趴下后是否结束会话；空 = 用 trial 默认（1 = keep，趴下不结束，X 才结束）
KEEP_AFTER_PRONE=""
# v3：启动后首个 A 的等待秒数；空 = 用 trial 默认 0（不因等待自动停）
STARTUP_A_WAIT=""
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) shift ;;  # accepted for launcher compatibility; always on
        --rise-exit) [[ $# -ge 2 ]] && RISE_EXIT=$2; shift 2 ;;
        --flatstep-vx)
            [[ $# -ge 2 ]] || { echo 'FATAL: --flatstep-vx needs a value' >&2; exit 2; }
            if [[ $2 == full ]]; then STEP_VX=1.2; else STEP_VX=$2; fi; shift 2 ;;
        --flatstep-vy)
            [[ $# -ge 2 ]] || { echo 'FATAL: --flatstep-vy needs a value' >&2; exit 2; }
            if [[ $2 == full ]]; then STEP_VY=0.5; else STEP_VY=$2; fi; shift 2 ;;
        --flatstep-wz)
            [[ $# -ge 2 ]] || { echo 'FATAL: --flatstep-wz needs a value' >&2; exit 2; }
            if [[ $2 == full ]]; then STEP_WZ=1.0; else STEP_WZ=$2; fi; shift 2 ;;
        --flatstep-cap-seconds)
            [[ $# -ge 2 ]] || { echo 'FATAL: --flatstep-cap-seconds needs a value' >&2; exit 2; }
            FLATSTEP_CAP=$2; shift 2 ;;
        --stair-cap-seconds)
            [[ $# -ge 2 ]] || { echo 'FATAL: --stair-cap-seconds needs a value' >&2; exit 2; }
            STAIR_CAP=$2; shift 2 ;;
        --chain-cap-seconds)
            [[ $# -ge 2 ]] || { echo 'FATAL: --chain-cap-seconds needs a value' >&2; exit 2; }
            CHAIN_CAP=$2; shift 2 ;;
        --stand-hold-seconds)
            [[ $# -ge 2 ]] || { echo 'FATAL: --stand-hold-seconds needs a value' >&2; exit 2; }
            STAND_HOLD=$2; shift 2 ;;
        --keep-after-prone) KEEP_AFTER_PRONE=1; shift ;;
        --stop-after-prone) KEEP_AFTER_PRONE=0; shift ;;
        --startup-a-wait-seconds)
            [[ $# -ge 2 ]] || { echo 'FATAL: --startup-a-wait-seconds needs a value' >&2; exit 2; }
            STARTUP_A_WAIT=$2; shift 2 ;;
        --glide-exit-wheel-dq)
            [[ $# -ge 2 ]] || { echo 'FATAL: --glide-exit-wheel-dq needs a value' >&2; exit 2; }
            EXIT_GATE_ARGS+=(--glide-exit-wheel-dq "$2"); shift 2 ;;
        --flatstep-exit-wheel-dq)
            [[ $# -ge 2 ]] || { echo 'FATAL: --flatstep-exit-wheel-dq needs a value' >&2; exit 2; }
            EXIT_GATE_ARGS+=(--flatstep-exit-wheel-dq "$2"); shift 2 ;;
        *) echo "FATAL: unexpected session option: $1" >&2; exit 2 ;;
    esac
done
STEP_GATE_ARGS=()
[[ -n "$STEP_VX" ]] && STEP_GATE_ARGS+=(--vx-limit "$STEP_VX")
[[ -n "$STEP_VY" ]] && STEP_GATE_ARGS+=(--vy-limit "$STEP_VY")
[[ -n "$STEP_WZ" ]] && STEP_GATE_ARGS+=(--wz-limit "$STEP_WZ")
[[ -n "$FLATSTEP_CAP" ]] && STEP_GATE_ARGS+=(--flatstep-cap-seconds "$FLATSTEP_CAP")
[[ -n "$STAIR_CAP" ]] && STEP_GATE_ARGS+=(--stair-cap-seconds "$STAIR_CAP")
[[ -n "$CHAIN_CAP" ]] && STEP_GATE_ARGS+=(--chain-cap-seconds "$CHAIN_CAP")
[[ -n "$STAND_HOLD" ]] && STEP_GATE_ARGS+=(--stand-hold-seconds "$STAND_HOLD")
if [[ "$KEEP_AFTER_PRONE" == 1 ]]; then STEP_GATE_ARGS+=(--keep-after-prone); fi
if [[ "$KEEP_AFTER_PRONE" == 0 ]]; then STEP_GATE_ARGS+=(--stop-after-prone); fi
[[ -n "$STARTUP_A_WAIT" ]] && STEP_GATE_ARGS+=(--startup-a-wait-seconds "$STARTUP_A_WAIT")
case "$RISE_EXIT" in
    descend|x|squat) ;;
    *) echo "FATAL: --rise-exit must be descend, x or squat" >&2; exit 2 ;;
esac
# FOUR-stage chain: the motion window floor is 300 s (the operator's rule is
# "two-stage 150 / three-stage 300 / four-stage >= 300"); the monitor tool caps
# the window at 300 s, so motion accepts exactly 300.
if [[ $DRY_RUN == 0 ]]; then
    # 2026-11-27 (operator): the four-in-one cycle test needs a longer window --
    # the session backstop is 900 s (= 15 min, kChainAbsoluteCapSeconds) and it
    # restarts on every B from the four-foot stand, so the monitoring should
    # cover a full 15-minute session (300 s = the old short-test default).
    if ! [[ $MONITOR_SECONDS =~ ^[0-9]+$ ]] || (( MONITOR_SECONDS != 0 && (MONITOR_SECONDS < 300 || MONITOR_SECONDS > 86400) )); then
        echo 'FATAL: monitor seconds must be 0 (unlimited, default) or 300..86400 for the five-strategy motion session' >&2
        exit 2
    fi
else
    if ! [[ $MONITOR_SECONDS =~ ^[0-9]+$ ]] || (( MONITOR_SECONDS < 10 || MONITOR_SECONDS > 300 )); then
        echo 'FATAL: dry-run monitor seconds must be 10..300' >&2
        exit 2
    fi
fi

cd /root/as2w_deploy || { echo "FATAL: /root/as2w_deploy missing" >&2; exit 4; }
STAMP=$(date +%Y%m%d-%H%M%S)
SESSION_LABEL=$MODE
[[ $DRY_RUN == 1 ]] && SESSION_LABEL=${MODE}-dry-run
SESS=/root/field_sessions/${STAMP}_${SESSION_LABEL}
mkdir -p "$SESS"
LOG=$SESS/session.log
log() { echo "[field-session] $*" | tee -a "$LOG"; }

BUILD=build-v66glideland-fsall16-stair5-1216v3
# 2026-12-11: the trial script inherits the build dir from here. The 14:12
# -go failure was a SECOND, stale `BUILD=` constant in the trial script
# (old dash name + new binary path -> publisher rc=127). One source now.
export AS2W_BUILD="$BUILD"
LAUNCH="bash tools/run_v66glideland_fsall16_stair5_1216v3_trial.sh"
TRIAL_SCRIPT=tools/run_v66glideland_fsall16_stair5_1216v3_trial.sh
BIN_NAME=as2w_v66glideland_fsall16_stair5_1216v3_factory_publish
GAIN_TRANSITION_ARGS="--stand-gain-transition-seconds 0 --stand-gain-transition-delay 0"
AUDIT_EXTRA_GATE="FOUR-STAGE AUDIT PASS"
BIN=$BUILD/deploy/robots/as2w/v66glideland_fsall16_stair5_1216v3/$BIN_NAME
SDK="env LD_LIBRARY_PATH=/root/unitree_sdk2_install/lib ./build-sdk2/as2w_sdk2"
# 2026-12-16 (D-NIC-20261216): the robot NIC name is NOT stable across CPRO
# reboots. Resolve inline (carrier UP + 192.168.123.x, then carrier UP + any
# IPv4, then eth0 + WARN) instead of trusting a name; export it so the trial
# publisher and every child process bind the same interface.
if [[ -n "${AS2W_ROBOT_NIC:-}" ]]; then
    NIC=$AS2W_ROBOT_NIC
else
    NIC=""
    for i in /sys/class/net/*; do
        dev=${i##*/}
        case "$dev" in lo|wl*|docker*|veth*|br-*|virbr*|tap*|tun*) continue ;; esac
        [[ "$(cat "$i/carrier" 2>/dev/null)" == 1 ]] || continue
        ip -4 -o addr show dev "$dev" 2>/dev/null | grep -q '192\.168\.123\.' || continue
        NIC=$dev; break
    done
    if [[ -z $NIC ]]; then
        for i in /sys/class/net/*; do
            dev=${i##*/}
            case "$dev" in lo|wl*|docker*|veth*|br-*|virbr*|tap*|tun*) continue ;; esac
            [[ "$(cat "$i/carrier" 2>/dev/null)" == 1 ]] || continue
            ip -4 -o addr show dev "$dev" 2>/dev/null | grep -q 'inet ' || continue
            NIC=$dev; break
        done
    fi
    if [[ -z $NIC ]]; then
        NIC=eth0
        log "WARN: no carrier-up interface with a robot-subnet address; falling back to eth0 (check the robot cable / the CPRO robot-NIC address)"
    fi
fi
export AS2W_ROBOT_NIC=$NIC
log "step0 robot NIC=$NIC"

log "mode=$MODE monitor=${MONITOR_SECONDS}s dry_run=$DRY_RUN rise_exit=$RISE_EXIT exit_gate_args=${EXIT_GATE_ARGS[*]:-<defaults 0.15/0.15>} step_envelope=${STEP_GATE_ARGS[*]:-default-1.2/0.5/1.0} dir=$SESS"
AVAILABLE_MB=$(df -Pm /root/as2w_deploy | awk 'END{print $4}')
# ~650 MB for a 900 s session (500 Hz low-capture + debug CSVs); 1024 MB for
# the old 300 s window.
# 2026-12-15 (v2 长时运行): 按秒数算磁盘门禁。实测 900 s ≈ 158 MB
# （low_capture_fast ≈96 KB/s、debug_lowcmd ≈60 KB/s、debug_policy ≈17 KB/s、
#   low_protection ≈10 KB/s ≈ 0.18 MB/s），留 1.7x 余量 + 600 MB 底：
#   NEED_MB = 600 + 0.30 * seconds   （7200 s -> 2760 MB）
NEED_MB=$(( 600 + MONITOR_SECONDS * 30 / 100 ))
(( MONITOR_SECONDS == 0 )) && NEED_MB=2048
(( NEED_MB < 1024 )) && NEED_MB=1024
[[ $AVAILABLE_MB =~ ^[0-9]+$ && $AVAILABLE_MB -ge $NEED_MB ]] || {
    log "FATAL: debug recording requires >=$NEED_MB MB free before control release (available=${AVAILABLE_MB:-?} MB)"; exit 5;
}

# ── 1. preflight: binary + audit + SHA (never skipped) ─────────────────────
if [[ ! -x $BIN ]]; then
    log "FATAL: publisher binary missing: $BIN (build it first: AS2W_V66GLIDELAND_FSALL16_STAIR5_1216V3_BUILD=ON bash tools/build_on_cpro.sh)"
    exit 4
fi
log "step1 binary: $BIN"
# 2026-12-10: SHA 清单换成"本二进制真正编译进去的源"（原先是 b14000/flatstep，CMake 根本没编）。
# 分两段，避免误伤：
#   * 必需 12 项（硬门禁，少一即 FATAL）：二进制 + trial 脚本 + 8 个模型文件 + 磁带 + r152 map。
#     这 12 项就是"安装 canonical"时一定会带上的（二进制 + models + tools + config）。
#   * 源文件溯源 13 项（可选，装了才打印）：canonical 只装二进制/模型/脚本时不打 FATAL，只 WARN。
#     —— 2026-12-10 实测 canonical 上就没有 risev71011000/glide_hand/automatic_hand 等 8 个源文件。
SHA_REQUIRED=14
SHA_REQUIRED_OUT=$(sha256sum \
  "$TRIAL_SCRIPT" \
  models/risev64m23000/deploy.yaml \
  models/risev64m23000/policy.onnx \
  models/mode2glide5000/deploy.yaml \
  models/mode2glide5000/mode2_v1_5000.onnx \
  models/landmode2/deploy.yaml \
  models/landmode2/policy.onnx \
  models/fsall16_kd1/deploy.yaml \
  models/fsall16_kd1/policy.onnx \
  models/v449/deploy.yaml \
  models/v449/v449.onnx \
  models/factorystand/stand_trajectory_official.csv \
  config/r152_measured.map "$BIN" 2>/dev/null)
printf '%s\n' "$SHA_REQUIRED_OUT" | tee -a "$LOG"
SHA_LINES=$(printf '%s\n' "$SHA_REQUIRED_OUT" | grep -c .)
[[ "$SHA_LINES" -eq "$SHA_REQUIRED" ]] || {
    log "FATAL: required SHA items incomplete ($SHA_LINES/$SHA_REQUIRED) -- a model/yaml/tape/binary is missing under /root/as2w_deploy (wrong install?)"
    exit 5
}
# 源文件溯源（可选；canonical 只装二进制/模型/脚本时不全，缺了只 WARN）
SHA_SRC_EXPECT=16
SHA_SRC_OUT=$(sha256sum \
  deploy/robots/as2w/common/as2w_publish.cpp \
  deploy/robots/as2w/risev64m23000/risev64m23000_controller.cpp \
  deploy/robots/as2w/risev64m23000/risev64m23000_controller.hpp \
  deploy/robots/as2w/glide/glide_controller.cpp \
  deploy/robots/as2w/glide/glide_controller.hpp \
  deploy/robots/as2w/glide/glide_hand_controller.cpp \
  deploy/robots/as2w/glide/glide_hand_controller.hpp \
  deploy/robots/as2w/glide/automatic_hand.hpp \
  deploy/robots/as2w/glide/hand_guidance.hpp \
  deploy/robots/as2w/glide/hand_envelope.hpp \
  deploy/robots/as2w/land/land_controller.cpp \
  deploy/robots/as2w/land/land_controller.hpp \
  deploy/robots/as2w/fsall16_kd1/fsall16_kd1_controller.cpp \
  deploy/robots/as2w/fsall16_kd1/fsall16_kd1_controller.hpp \
  deploy/robots/as2w/v449/v449_controller.cpp \
  deploy/robots/as2w/v449/v449_controller.hpp 2>/dev/null)
printf '%s\n' "$SHA_SRC_OUT" | tee -a "$LOG"
SHA_SRC_LINES=$(printf '%s\n' "$SHA_SRC_OUT" | grep -c .)
[[ "$SHA_SRC_LINES" -eq "$SHA_SRC_EXPECT" ]] || \
    log "WARN: source provenance incomplete ($SHA_SRC_LINES/$SHA_SRC_EXPECT) -- canonical 只装了二进制/模型/脚本时属正常（不影响运动；但 audit/policy 版本溯源只有部分）"
# 2026-12-10 (v4): R2 取代 deploy-active.yaml —— 不再需要换 yaml 才能进 Active。
# 每次进入 Glide 都从 yaml 的 shadow 起步，由 R2 上升沿在现场切换。
if [[ ! -x build-sdk2/as2w_sdk2 ]]; then
    log "FATAL: build-sdk2/as2w_sdk2 missing (run sdk-build first)"
    exit 4
fi
AUDIT_FULL=$($BIN models/risev64m23000/deploy.yaml config/r152_measured.map --zero-b-trial --stand t2 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stair-model models/v449/deploy.yaml \
    $GAIN_TRANSITION_ARGS --offline-audit 2>&1)
HIPLINE=$(echo "$AUDIT_FULL" | grep -a 'HIP FRAME' | tail -1)
BUILDLINE=$(echo "$AUDIT_FULL" | grep -a 'AS2W BUILD:' | tail -1)
TAPELINE=$(echo "$AUDIT_FULL" | grep -a 'STAND TRAJECTORY loaded' | tail -1)
GLIDELINE=$(echo "$AUDIT_FULL" | grep -a 'THREE-STAGE: glide model loaded' | tail -1)
LANDLINE=$(echo "$AUDIT_FULL" | grep -a 'THREE-STAGE: land model loaded' | tail -1)
FLATLINE=$(echo "$AUDIT_FULL" | grep -a 'FOUR-STAGE: flatstep model loaded' | tail -1)
CHAINLINE=$(echo "$AUDIT_FULL" | grep -a 'FOUR-STAGE CHAIN:' | tail -1)
DEVIATION=$(echo "$AUDIT_FULL" | grep -a 'CONTRACT DEVIATION' | tail -1)
AUDIT=$(echo "$AUDIT_FULL" | tail -1)
log "step1 hip frame: ${HIPLINE:-<missing>}"
log "step1 build: ${BUILDLINE:-<missing>}"
log "step1 tape: ${TAPELINE:-<missing>}"
log "step1 models: ${GLIDELINE:-<missing>}"
log "step1 models: ${LANDLINE:-<missing>}"
log "step1 models: ${FLATLINE:-<missing>}"
log "step1 chain: ${CHAINLINE:-<missing>}"
log "step1 deviation: ${DEVIATION:-<missing>}"
log "step1 audit: $AUDIT"
[[ "$HIPLINE" == *"map hip sign=1"* ]] || { log "FATAL: map hip sign is not +1; the factory tape/pose conversion assumes +1"; exit 5; }
[[ "$AUDIT_FULL" == *"FACTORY-STAND AUDIT PASS"* ]] || { log "FATAL: factory-stand audit line missing"; exit 5; }
[[ "$AUDIT_FULL" == *"FACTORY-STAND DIRECT AUDIT PASS"* ]] || { log "FATAL: factorystand direct-takeover audit line missing"; exit 5; }
[[ -n "$GLIDELINE" ]] || { log "FATAL: glide model did not load (two-stage chain broken)"; exit 5; }
# 2026-12-10 (operator, 方案A) 批次标识门禁 —— 放在所有参数门禁之前：
# 同一个部署名 v66glideland_fsall16 已被 10 个批次共用，路径和文件名分不出批次，
# 只有这一行能证明"CPRO 上跑的确实是本批二进制"。改批次必须三处同值：
#   as2w_publish.cpp 的 kBuildTag / 本脚本的 EXPECTED_BUILD / deploy.txt 的 "# build="
# 校验工具：部署测试\02_现场操作\工具\检查批次标识.py
EXPECTED_BUILD=1216-flatstep5-v3
[[ "$BUILDLINE" == *"tag=$EXPECTED_BUILD"* ]] || {
    log "FATAL: build tag mismatch -- binary printed '${BUILDLINE:-<nothing>}' but this session expects tag=$EXPECTED_BUILD."
    log "FATAL: the CPRO is running a DIFFERENT batch under the same deploy name; install this batch first."
    exit 5
}
[[ "$GLIDELINE" == *"build=$EXPECTED_BUILD"* ]] || {
    log "FATAL: glide load line does not carry build=$EXPECTED_BUILD (wrong batch installed on the CPRO?)."
    exit 5
}
log "step1 build tag OK: $EXPECTED_BUILD"
[[ "$AUDIT_FULL" == *"RETURNSTAND PRE-PHASE"* ]] || { log "FATAL: the 0.5 s ReturnStand pre-phase is missing from the audit output (wrong binary?)"; exit 5; }
log "step1 ReturnStand pre-phase: present (0.5 s)"
# 2026-12-15: strategy 2 is the Mode2 glide V1.4-5000 + hand V2.0 delivery.
# The host component (V1.1-U parking / V2.0 hand) is byte-identical to the
# 1214 batch -- only the ONNX moved 2000 -> 5000, and the model directory was
# renamed so a stale yaml from the previous batch can no longer pass.
# printed model_version + onnx file name + the front/rear kp split (the audit
# prints them), so a 26000 or V4.9 yaml left in models/glide cannot pass.
[[ "$GLIDELINE" == *"model_version=as2w-biped-glide-mode2-v1.4-5000-hand-v2.0"* ]] || { log "FATAL: glide stage is not the Mode2 glide V1.4-5000 hand V2.0 delivery (model_version missing/wrong)"; exit 5; }
[[ "$GLIDELINE" == *"onnx=mode2_v1_5000.onnx"* ]] || { log "FATAL: glide stage did not load mode2_v1_5000.onnx (onnx= token missing/wrong)"; exit 5; }
[[ "$GLIDELINE" == *"front_kp=4/2/25"* ]] || { log "FATAL: glide front-leg kp pattern is not 4/2/25 (Mode2 contract)"; exit 5; }
[[ "$GLIDELINE" == *"rear_kp=25"* ]] || { log "FATAL: glide rear-leg kp is not 25 (V4.11 contract)"; exit 5; }
# 2026-12-10 20:45 操作员：手控包线由交付的 +-0.20 放宽到 +-0.50（合同偏差 D2）。
# 0.60 仍是摇杆包线；手控 0.50 由组件 deployment_limits 生效，audit 会打印两个值，这里钉死。
[[ "$GLIDELINE" == *"hand_vx_limit=0.5"* ]] || { log "FATAL: hand vx limit is not 0.50 m/s (D2)"; exit 5; }
[[ "$GLIDELINE" == *"hand_wz_limit=0.5"* ]] || { log "FATAL: hand wz limit is not 0.50 rad/s (D2)"; exit 5; }
# 2026-12-10 (v4, R2 牵手): the shipped yaml must start in SHADOW -- entry
# always begins shadow, and only an R2 rising edge (centred stick) may switch
# to active; there is no deploy-active.yaml swap any more. If this token says
# active, a wrong yaml was installed.
[[ "$GLIDELINE" == *"hand_start=shadow"* ]] || { log "FATAL: the hand stage must start SHADOW after the rise (hand_start= token wrong)"; exit 5; }
[[ "$GLIDELINE" == *"hand_switch=r2(bit4/0x10)"* ]] || { log "FATAL: the R2 hand-mode switch is not compiled in (hand_switch= token missing)"; exit 5; }
# 2026-12-14 (batch v3): 动态停车后处理 V1.1-U，且不得再叠加固定偏置。
[[ "$GLIDELINE" == *"parking=V1.1-U"* ]] || { log "FATAL: the dynamic parking post-process V1.1-U is not loaded (parking= token missing/wrong)"; exit 5; }
[[ "$GLIDELINE" == *"fixed_vx_bias=0"* ]] || { log "FATAL: a fixed vx bias is installed on top of V1.1-U (fixed_vx_bias= token wrong)"; exit 5; }
log "step1 glide parking: V1.1-U dynamic, fixed_vx_bias=0 (drift loop instead of a fixed bias)"
# 2026-12-10 (operator): kp/kd 按 AUTO-HAND v3 交接文档 —
#   前腿（手臂）覆盖增益 Kp 8/4/25、Kd 0.2/0.2/0.8（legacy/shadow/active 与全部
#   hand_phase 共用）；deploy.yaml 的 front_kp=4/2/25 / leg_kd=0.8 是 ONNX 策略合同，
#   两者都在加载行里，必须同时对上。
[[ "$GLIDELINE" == *"arm_kp=4/2/25"* ]] || { log "FATAL: arm overlay kp is not 8/4/25 (AUTO-HAND v3 handover doc)"; exit 5; }
[[ "$GLIDELINE" == *"arm_kd=0.2/0.2/0.8"* ]] || { log "FATAL: arm overlay kd is not 0.2/0.2/0.8 (AUTO-HAND v3 handover doc)"; exit 5; }
[[ "$GLIDELINE" == *"front_kp=4/2/25"* ]] || { log "FATAL: glide policy front kp contract is not 10/5/10"; exit 5; }
[[ "$GLIDELINE" == *"rear_kp=25"* ]] || { log "FATAL: glide policy rear kp is not 25"; exit 5; }
[[ -n "$LANDLINE" ]] || { log "FATAL: land model did not load (three-stage chain broken)"; exit 5; }
[[ -n "$FLATLINE" ]] || { log "FATAL: flatstep model did not load (four-stage chain broken / wrong binary?)"; exit 5; }
[[ -n "$DEVIATION" ]] || { log "FATAL: the landing contract-deviation line is missing (wrong binary?)"; exit 5; }
[[ "$AUDIT_FULL" == *"$AUDIT_EXTRA_GATE"* ]] || { log "FATAL: $MODE audit line missing ($AUDIT_EXTRA_GATE)"; exit 5; }
log "step1 variant: $AUDIT_EXTRA_GATE"
# Print the WHOLE four-stage audit line: it carries the stepping cap, the
# automatic-glide statement, both zero-speed gates and the statement that the
# rise/glide/land stages and the B14000 protection table are unchanged.
FOURSTAGELINE=$(echo "$AUDIT_FULL" | grep -a 'FOUR-STAGE AUDIT PASS:' | tail -1)
log "step1 four-stage: ${FOURSTAGELINE:-<missing>}"
[[ -n "$FOURSTAGELINE" ]] || { log "FATAL: four-stage audit line missing"; exit 5; }
[[ "$FOURSTAGELINE" == *"FLATSTEP v9 stepping"* ]] || { log "FATAL: the audit line does not name the FLATSTEP v9 stage"; exit 5; }
[[ "$FOURSTAGELINE" == *"AUTO glide 1 s"* ]] || { log "FATAL: the audit line does not carry the automatic 1 s glide switch"; exit 5; }
[[ "$FOURSTAGELINE" == *"zero-speed gate"* ]] || { log "FATAL: the audit line does not carry the zero-speed gates"; exit 5; }
[[ "$FOURSTAGELINE" == *"2026-11-25 B14000 one"* ]] || { log "FATAL: the protection table is not the 2026-11-25 B14000 one"; exit 5; }

# ── 策略5 (v449 楼梯/斜坡合一) 专用门禁 ──────────────────────────────
# 策略5 是本批唯一的新策略，从未上过真机（交付状态 DRY_RUN_ONLY，交付方自己的
# MuJoCo 部署合同筛查 FAIL）。以下 token 证明装的确实是 stair5 批二进制、轮阻尼
# 是 C6 修订值、且状态机里"L1 按住唯一入口 / START 回四足站定"这条链真的编进去了。
STAIRLINE=$(echo "$AUDIT_FULL" | grep -a 'FIVE-STAGE: stair model loaded' | tail -1)
FIVESTAGELINE=$(echo "$AUDIT_FULL" | grep -a 'FIVE-STAGE AUDIT PASS:' | tail -1)
STARCHAIN=$(echo "$AUDIT_FULL" | grep -a 'FIVE-STAGE CHAIN:' | tail -1)
FSM5=$(echo "$AUDIT_FULL" | grep -a 'FSM CONTRACT (' | tail -1)
KEYMAP5=$(echo "$AUDIT_FULL" | grep -a 'FIVE-STAGE KEY MAP' | tail -1)
log "step1 stair model: ${STAIRLINE:-<missing>}"
log "step1 five-stage: ${FIVESTAGELINE:-<missing>}"
log "step1 stair chain: ${STARCHAIN:-<missing>}"
log "step1 key map: ${KEYMAP5:-<missing>}"
[[ -n "$STAIRLINE" ]] || { log "FATAL: strategy 5 (v449) model did not load -- wrong binary?"; exit 5; }
[[ "$STAIRLINE" == *"v449-l28-d6-r1"* ]] || { log "FATAL: stair model_version is not v449-l28-d6-r1"; exit 5; }
[[ "$STAIRLINE" == *"memory 4"* ]] || { log "FATAL: stair obs does not report memory 4 (v449 contract)"; exit 5; }
[[ "$STAIRLINE" == *"wheels 0/1"* ]] || { log "FATAL: stair wheels are not 0/1 (v449 delivery)"; exit 5; }
[[ "$STAIRLINE" == *"|vx|<=0.4"* ]] || { log "FATAL: stair envelope |vx|<=0.4 is not compiled in"; exit 5; }
[[ "$STAIRLINE" == *"L1 HOLD entry (FORCE, stand gate bypassed)"* ]] || { log "FATAL: the L1-hold FORCE entry tag is not in the stair load line"; exit 5; }
[[ "$STAIRLINE" == *"motion_gate CLOSED"* ]] || { log "FATAL: stair source motion_gate is not CLOSED"; exit 5; }
[[ "$STAIRLINE" == *"raw graph (heading assist OFF)"* ]] || { log "FATAL: stair raw-graph/no-heading-assist tag missing"; exit 5; }
[[ "$STAIRLINE" == *"build=$EXPECTED_BUILD"* ]] || { log "FATAL: stair load line does not carry build=$EXPECTED_BUILD"; exit 5; }
[[ -n "$FIVESTAGELINE" ]] || { log "FATAL: FIVE-STAGE AUDIT PASS line missing -- the five-strategy state machine is not in this binary"; exit 5; }
[[ "$FIVESTAGELINE" == *"ENTRY = HOLD L1"* ]] || { log "FATAL: the HOLD-L1 entry rule is not in this binary"; exit 5; }
[[ "$FIVESTAGELINE" == *"FixedStand: stand gate bypassed"* ]] || { log "FATAL: the FORCE entry (stand gate bypassed) rule is missing"; exit 5; }
[[ "$FIVESTAGELINE" == *"EXIT = RELEASE L1"* ]] || { log "FATAL: the RELEASE L1 exit rule is missing"; exit 5; }
[[ "$FIVESTAGELINE" == *"stair-class table"* ]] || { log "FATAL: the stair-class protection table is not reported"; exit 5; }
[[ "$FIVESTAGELINE" == *"NO run-time cap by default"* ]] || { log "FATAL: strategy 5 is not reported as NO-CAP-by-default (wrong binary? kStairWalkCapSeconds must be 0)"; exit 5; }
[[ "$FIVESTAGELINE" == *"chain cap OFF by default"* ]] || { log "FATAL: the chain cap OFF-by-default (unlimited) line is not reported"; exit 5; }
[[ "$FIVESTAGELINE" == *"FORCE"* ]] || { log "FATAL: the FORCE L1 entry rule is not reported"; exit 5; }
[[ "$FIVESTAGELINE" == *"DIRECT ReturnStand 1.0 s"* ]] || { log "FATAL: the direct 1.0 s ReturnStand exit rule is not reported"; exit 5; }
[[ -n "$STARCHAIN" ]] || { log "FATAL: FIVE-STAGE CHAIN line missing"; exit 5; }
[[ "$STARCHAIN" == *"strategies 1-4 byte-identical"* ]] || { log "FATAL: the batch does not claim strategies 1-4 unchanged"; exit 5; }
[[ -n "$FSM5" ]] || { log "FATAL: five-strategy FSM CONTRACT line missing"; exit 5; }
[[ "$FSM5" == *"L1 is only read in FixedStand and FlatstepWalk"* ]] || { log "FATAL: the HOLD L1 reader-state list is not printed"; exit 5; }
# v3 测试时间无限制：编译默认链路 0 / 站定自趴 0；trial 另传 --keep-after-prone --startup-a-wait-seconds 0。
BACKSTOPS=$(echo "$AUDIT_FULL" | grep -a 'SESSION BACKSTOPS (v3)' | tail -1)
log "step1 session backstops (compiled defaults): ${BACKSTOPS:-<missing>}"
[[ -n "$BACKSTOPS" ]] || { log "FATAL: SESSION BACKSTOPS line missing (wrong binary?)"; exit 5; }
[[ "$BACKSTOPS" == *"chain_cap_s=0"* ]] || { log "FATAL: compiled chain cap is not 0 (v3 unlimited test time)"; exit 5; }
[[ "$BACKSTOPS" == *"stand_hold_s=0"* ]] || { log "FATAL: compiled stand-hold timeout is not 0 (v3 unlimited test time)"; exit 5; }
# the FIVE-STAGE KEY MAP banner is printed by the MOTION start-up path, not by
# --offline-audit (the audit returns before it), so it is informational here.
[[ -n "$KEYMAP5" ]] || log "step1 key map: printed by the motion start-up path (not by --offline-audit)"
log "step1 strategy-5 contract: HOLD-L1 FORCE entry (stand gate bypassed; hold request kept while held), RELEASE = direct 1.0 s ReturnStand when wheels/tilt unstable else stair brake, v449, operator envelope 0.40/0.20/0.40, NO time cap by default, chain cap OFF by default OK"
WINDOWLINE=$(echo "$AUDIT_FULL" | grep -a 'THREE-STAGE AUDIT PASS:' | tail -1)
log "step1 chain window: ${WINDOWLINE:-<missing>}"
[[ -n "$WINDOWLINE" ]] || { log "FATAL: three-stage audit line missing"; exit 5; }
[[ "$WINDOWLINE" == *"Mode2-v6.4-rise(risev64m23000) rise 25/0.8"* ]] || { log "FATAL: the audit line does not name the Mode2-v6.4-rise(risev64m23000) 25/0.8 rise stage"; exit 5; }
[[ "$WINDOWLINE" == *"0.3..0.8"* ]] || { log "FATAL: glide speed window is not 0.30..0.80 m/s in this binary"; exit 5; }
[[ "$WINDOWLINE" == *"glide Mode2 V1.4-5000"* ]] || { log "FATAL: the audit line does not name the Mode2 glide V1.4-5000 stage"; exit 5; }
[[ "$WINDOWLINE" == *"NO time cap"* ]] || { log "FATAL: this binary still time-caps the glide"; exit 5; }
[[ "$WINDOWLINE" == *"Y = landmode2"* ]] || { log "FATAL: the audit line does not name the landmode2 Y stage"; exit 5; }
[[ "$WINDOWLINE" == *"FixedStand 200/4"* ]] || { log "FATAL: the audit line does not name the landing -> FixedStand 200/4 exit"; exit 5; }
[[ "$AUDIT" == *"AUDIT PASS"* ]] || { log "FATAL: offline audit FAILED"; exit 5; }

# ── 2. DDS probe: LowState alive (read-only) ───────────────────────────────
PROBE=$($SDK low-state $NIC rt/lowstate 1 2>&1 | grep -a '^low ' | tail -1)
log "step2 probe: ${PROBE:-<no packets>}"
PACKETS=$(echo "$PROBE" | grep -oP 'packets=\K[0-9]+' || echo 0)
MACHINE=$(echo "$PROBE" | grep -oP 'mode_machine=\K[0-9]+' || echo 0)
[[ "$PACKETS" -ge 100 ]] || { log "FATAL: LowState not flowing (got $PACKETS pkts/s). Robot/link down?"; exit 5; }
[[ "$MACHINE" == 2 ]] || { log "FATAL: mode_machine=$MACHINE (expected 2). Unexpected firmware state."; exit 5; }

# ── 3. control rights ──────────────────────────────────────────────────────
check_mode() { $SDK motion-mode $NIC 2>&1 | grep -a 'CheckMode'; }
get_fsm() { $SDK sport-command $NIC get-state 2>&1 | grep -a 'fsm_name'; }

MM=$(check_mode)
log "step3 motion-mode: $MM"
RC_PARSE=$(echo "$MM" | grep -oP 'rc=\K[0-9]+' || echo 999)
[[ "$RC_PARSE" == 0 ]] || { log "FATAL: CheckMode rc=$RC_PARSE (main controller unreachable?)"; exit 5; }
NAME=$(echo "$MM" | grep -oP 'name=\K\S*' || true)

if [[ -n "$NAME" ]]; then
    [[ $DRY_RUN == 1 ]] && { log "dry-run: factory mode ($NAME); would stand-down-if-standing + ReleaseMode here"; exit 0; }
    log "step3 factory control ($NAME): ensure prone before releasing"
    FSM=$(get_fsm)
    log "step3 current fsm: ${FSM:-<unreachable>}"
    if ! echo "$FSM" | grep -q 'ai_damping'; then
        log "step3 not prone -> official stand-down"
        $SDK sport-command $NIC stand-down >>"$LOG" 2>&1
        for i in $(seq 1 15); do
            sleep 2
            FSM=$(get_fsm)
            log "step3 wait prone ($i): ${FSM:-<unreachable>}"
            echo "$FSM" | grep -q 'ai_damping' && break
        done
        if ! echo "$FSM" | grep -q 'ai_damping'; then
            log "step3 stand-down RPC did not reach ai_damping; use the FACTORY REMOTE to prone the dog now."
            log "step3 waiting up to 60s for ai_damping via remote..."
            for i in $(seq 1 30); do
                sleep 2
                FSM=$(get_fsm)
                echo "$FSM" | grep -q 'ai_damping' && break
            done
            echo "$FSM" | grep -q 'ai_damping' || { log "FATAL: dog not prone; aborting, no ReleaseMode"; exit 5; }
        fi
    fi
    log "step3 prone confirmed -> ReleaseMode"
    REL=$($SDK motion-release $NIC 2>&1 | grep -a 'ReleaseMode')
    log "step3 release: $REL"
    echo "$REL" | grep -q 'rc=0' || { sleep 5; REL=$($SDK motion-release $NIC 2>&1 | grep -a 'ReleaseMode'); log "step3 release retry: $REL"; }
    echo "$REL" | grep -q 'rc=0' || { log "FATAL: ReleaseMode failed"; exit 5; }
    MM2=$(check_mode)
    log "step3 recheck: $MM2"
    echo "$MM2" | grep -q 'name=$' || echo "$MM2" | grep -qE 'name= *$' || { log "FATAL: service still active after release"; exit 5; }
else
    log "step3 already released (name empty) -> continue"
fi

# ── 4. LowState quality check: ~1 kHz + 16-axis mode=0 (no other writer) ──
CAP=$($SDK low-capture $NIC rt/lowstate 2 200 2>&1 | grep -a '^LOW_SAMPLE,' | tail -1)
log "step4 sample: $(echo "$CAP" | cut -c1-120)"
N=$(echo "$CAP" | grep -oP '^\s*LOW_SAMPLE,[0-9.]+,\K[0-9]+' || echo 0)
MODES16=$(echo "$CAP" | python3 -c '
import sys
line = sys.stdin.read().strip()
f = line.split(",")
if len(f) < 14 + 35*6: print("?"); sys.exit()
modes = set(f[14+i*6+4] for i in range(16))
print(",".join(sorted(modes)))' 2>/dev/null || echo '?')
log "step4 packets=$N 16-axis modes={$MODES16}"
[[ "$N" -ge 1500 ]] || { log "FATAL: LowState degraded ($N/2s, expect >=1500)"; exit 5; }
[[ "$MODES16" == "0" ]] || { log "FATAL: 16-axis mode={$MODES16} but expected all 0 — another LowCmd writer is active! Close it first."; exit 5; }
PRONE_Q=$(echo "$CAP" | python3 -c '
import sys
f=sys.stdin.read().strip().split(",")
try:
  q=[float(f[14+i*6]) for i in (2,5,8,11)]
  print("yes" if all(-3.0 < x < -2.4 for x in q) else "no:"+",".join(f"{x:.3f}" for x in q))
except (ValueError,IndexError):
  print("invalid")' 2>/dev/null || echo invalid)
log "step4 prone calf gate=$PRONE_Q"
[[ $PRONE_Q == yes ]] || { log "FATAL: the four-stage trial requires the measured prone four-calf baseline"; exit 5; }

if [[ $DRY_RUN == 1 ]]; then
    log "dry-run: steps 1-4 PASS; would now start monitoring + the four-stage launcher (rise-exit=$RISE_EXIT)"
    exit 0
fi

# ── 5. local monitoring (background, CPRO-local files) ─────────────────────
# 2026-11-27 FIELD FIX: the SDK2 monitor tools REJECT any window >300 s
# ("Seconds must be 1..300"), so the 900 s session produced two 23-byte error
# logs and NO 500 Hz / protection data at all. Run them in <=300 s chunks that
# append to the same files, covering the whole session.
CHUNK_MAX=300
monitor_chunks() {
    # v3: MONITOR_SECONDS=0 = unlimited; keep capturing in <=300 s chunks until
    # the launcher finishes and this background process is killed at the end.
    local remaining=$MONITOR_SECONDS this p1 p2 warned=0 avail
    while [[ $remaining == 0 ]] || (( remaining > 0 )); do
        # v3 long session: ~0.18 MB/s of logs (~650 MB/h). Warn (log only, never
        # stop motion) when the disk drops below 1 GB so the operator can pull
        # and archive the session in time.
        avail=$(df -Pm /root/as2w_deploy 2>/dev/null | awk 'END{print $4}')
        if [[ $avail =~ ^[0-9]+$ ]] && (( avail < 1024 )) && (( warned == 0 )); then
            log "WARN: disk free ${avail} MB < 1024 MB during a long session -- pull/archive logs soon (session keeps running)"
            warned=1
        fi
        if [[ $remaining == 0 ]]; then this=$CHUNK_MAX; else this=$(( remaining < CHUNK_MAX ? remaining : CHUNK_MAX )); fi
        nice -n 10 $SDK low-capture "$NIC" rt/lowstate "$this" 2 >>"$SESS/low_capture_fast.log" 2>&1 &
        p1=$!
        nice -n 10 $SDK low-protection "$NIC" "$this" >>"$SESS/low_protection.log" 2>&1 &
        p2=$!
        wait "$p1" 2>/dev/null || true
        wait "$p2" 2>/dev/null || true
        if [[ $remaining == 0 ]]; then continue; fi
        remaining=$(( remaining - this ))
    done
}
: >"$SESS/low_capture_fast.log"
: >"$SESS/low_protection.log"
log "step5 starting monitoring (${MONITOR_SECONDS}s; 0 = unlimited) in <=${CHUNK_MAX}s chunks (low-capture 2ms + low-protection, appended)"
monitor_chunks &
MON=$!
rm -f debug_policy.csv debug_lowcmd.csv policy_diag.log hand_command_trace.csv

# ── 6. launch publisher (its own verified wake sequence) ──────────────────
log "step6 launching: $LAUNCH --rise-exit $RISE_EXIT ${EXIT_GATE_ARGS[*]:-}"
log "    >>> Passive ready expected in ~3-5s; then hand the remote to the operator."
log "    >>> A     = factorystand: measured ai_stand_up tape, legs 200/4 held (NO 55/2 blend), wheels 0/0.5."
log "    >>> start = FLATSTEP v9 stepping (legs 55/2, wheels 0/1): LY = vx, LX = vy, RX = wz"
log "    >>>         ENVELOPE: 2026-12-14 operator 1.2 / 0.5 / 1.0 m/s (vx narrowed to avoid leg strikes)"
log "    >>>         optional narrow: --flatstep-vx X --flatstep-vy Y --flatstep-wz Z (e.g. 0.10 0 0)"
log "    >>>         inside the deploy.yaml envelope; sticks centred = stand still."
log "    >>>         start AGAIN = back to the four-foot stand (2.5 s blend), only at zero speed."
log "    >>>         CAP: v3 default OFF (0 = unlimited); --flatstep-cap-seconds 30..600 re-enables"
log "    >>> 时间限制（v3 操作员：测试时间无限制）：策略5 无上限；链路上限 0=关（--chain-cap-seconds 300..14400 可重开）；"
log "    >>>         四足站姿自动趴下 0=关（--stand-hold-seconds 0.5..7200 可重开）；策略4 单次上限 0=关（--flatstep-cap-seconds 30..600 可重开）；"
log "    >>>         会话监控窗口默认 0=无限（--MonitorSeconds 300..86400 可设；0 时按 300 s 分块一直录到退出）。"
log "    >>> HOLD L1 = 策略5 v449 (L28/D6) 楼梯/斜坡合一 —— 本批唯一新策略（源 motion_gate CLOSED / SIM_ONLY）。"
log "    >>>         入口 = 按住 L1 >= 1 s，强行进入：四足站定直接进（跳过站姿门）；策略4 行走中按住 = 零速门 ->"
log "    >>>         回四足站定 2.5 s -> 自动进（按住不用松手重按；期间松开 L1 则取消；在其他状态按住 = 到四足站定时生效）。"
log "    >>>         按住期间模型一直跑（LY=vx<=0.40 LX=vy<=0.20 RX=wz<=0.40），不用再按任何键。"
log "    >>>         松开 L1（或 START）= 退出：若轮速不稳（max|wheel dq|>0.5）或前倾（upright<0.85）则"
log "    >>>         直接 ReturnStand 1.0 s 混合回固定站姿（不再走楼梯刹车、不再等轮速稳定门）；否则走楼梯刹车。"
log "    >>>         策略5 内 A/B 被忽略（L1 必须保持按住），Y = 趴下，X = 急停。退出瞬间（ReturnStand 1 s 内）再按住 L1 = 回站后自动再进。"
log "    >>>         倾斜保护：upright < 0.53（gravity_z > -0.53，约 58°）控制器自己 disarm -> 被动阻尼。"
log "    >>>         Y during stepping = prone. 策略4 上限默认关。"
log "    >>>         会话结束：v3 趴下不再自动结束（A 可再起一轮）；结束用 X（任意状态急停 -> 3 s 后干净退出），或趴下后 Ctrl+C。"
log "    >>>         启动后首个 A 不再因 120 s 未按而自动停；要恢复旧行为：-StopAfterProne / -StartupAWaitSeconds 120。"
log "    >>>         楼梯类保护表 warn 只记日志（爬楼梯中途自动刹车本身就是摔），只有 hard 才停。"
log "    >>> B     = Mode2 v6.4 low-PD rise (risev64m23000) DIRECT takeover (legs 25/0.8, wheels 0/0.5), zero command,"
log "    >>>         0.5 s ReturnStand standard-stand pre-phase first; cap 10 s."
log "    >>>         From the stepping state B needs zero speed + the stand pose."
log "    >>>         NO second B needed: the glide starts AUTOMATICALLY 1 s after the reared"
log "    >>>         stance settles ('reared stance not settled yet' until then). B switches at once."
log "    >>> glide = Mode2 V1.4-5000 + hand V2.0, DIRECT takeover (front legs kp 4/2/25, rear 25, kd 0.8; wheels 0/0.5), NO time cap."
log "    >>>         hand (Mode2 V2.0): entry is SHADOW -- 只解算并写 hand_command_trace.csv，不发力；"
log "    >>>         摇杆回中后短按一次 R2（bit4 0x0010）切 Active，再拉任一前轮即出速度。"
log "    >>>         R2 再按一次回 Shadow；摇杆未回中时 R2 不切换。"
log "    >>>         （前拉 = vx，侧扭 = yaw）。0 命令的漂移由交付的 V1.1-U 动态停车环处理，"
log "    >>>         宿主不再叠加任何固定偏置（parking=V1.1-U / fixed_vx_bias=0）。"
log "    >>>         摇杆仍有优先权：推杆时手控不接管。"
log "    >>>         hand envelope +-0.50 m/s / +-0.50 rad/s (delivered V2.0 value);"
log "    >>>         the 0.30..0.80 window above is the JOYSTICK path;"
log "    >>>         hand vx = 2*(pull-9 mm), so 0.50 m/s needs ~26 cm of hand travel."
log "    >>>         RELEASE DOES NOT STOP: in the delivered Active 4 N/5 s sim the 5 s post-"
log "    >>>         release displacement was 3.8-7.4 cm and none of the 4 runs met the final"
log "    >>>         0.5 s park criterion. Stop with the stick (centre LY -> Y brake) or X."
log "    >>>         LY = vx (|vx| window 0.30..0.80 m/s, reverse allowed), RX = yaw (|wz| <= 0.6 rad/s)."
log "    >>> Y     = landmode2 (two wheels -> four), only at ZERO SPEED (|wheel dq| <= the gate value"
log "    >>>         for 0.30 s) and in the reared band ('Y deferred' otherwise) -> FixedStand 200/4."
log "    >>>         0.4 s in-state ramp, NO LandHold/ReturnStand; Y = FixSquat, X = emergency."
log "    >>> 2026-12-03 rev E GAIN SETTINGS (delivered values in brackets where different):"
log "    >>>     rise legs 25/0.8 + wheels 0/0.5 [delivered v6.4]; landing legs 40/1 [delivered], wheels 0/1;"
log "    >>>     flatstep legs 55/2 [delivered] + wheels 0/1 [delivered 0/2]; A 200/4 unchanged; glide Mode2 front 4/2/25 + rear 25/0.8 [delivered], wheels 0/0.5."
log "    >>> OUTDOOR RUN hard requirements: dry, high-friction, level ground only;"
log "    >>>     >=2.0 m clear floor ahead (the glide has no time cap and the landing rolls"
log "    >>>     forward while it settles), >=1.0 m around for the stepping state,"
log "    >>>     >=0.4 m behind for the descend path."
if [[ $RISE_EXIT == descend ]]; then
    log "    >>> fallback cycle end = DEPLOYMENT DESCEND (front legs first, wheels -2.5 rad/s, rear legs to stand) -> four-foot stand -> Y/timeout squat."
elif [[ $RISE_EXIT == x ]]; then
    log "    >>> fallback cycle end = EmergencyDamping (passive). Harnessed/slung test only."
else
    log "    >>> fallback cycle end = direct FixSquat (belly landing). Fallback only."
fi
log "    >>> X = emergency passive in any state; Ctrl+C is not a motion e-stop."
$LAUNCH --rise-exit "$RISE_EXIT" "${EXIT_GATE_ARGS[@]+"${EXIT_GATE_ARGS[@]}"}" ${STEP_GATE_ARGS[@]+"${STEP_GATE_ARGS[@]}"} 2>&1 | tee "$SESS/publisher.log"
RC=${PIPESTATUS[0]}
log "publisher exited rc=$RC"

if [[ -f policy_diag.log ]]; then
    cp policy_diag.log "$SESS/policy_diag.log"
    rm -f policy_diag.log
    log "policy diagnostics archived: policy_diag.log ($(wc -l < "$SESS/policy_diag.log") lines)"
fi
# 2026-12-10: hand_command_trace.csv is the AUTO-HAND **command** trace
# (30 cols, one row per 20 ms glide policy frame, written by an async thread).
# Key columns: hand_mode (shadow|active), r2_toggled (1 only on the switch frame),
# authority (who controls), hand_phase (0-6 = 准备/中位/纵向/转向/减速/保护/等待回中),
# side, solved_vx_raw_m_s + solved_wz_raw_rad_s (raw inverse solve, unclamped),
# hand_request_* (clamped+slewed), onnx_vx/vy/wz (what the policy actually consumed),
# rear-wheel dq targets vs measured.
for name in debug_policy.csv debug_lowcmd.csv hand_command_trace.csv; do
    if [[ -s $name ]]; then
        mv -- "$name" "$SESS/$name"
        log "debug diagnostics archived: $name ($(wc -l < "$SESS/$name") lines)"
    else
        log "FATAL: debug diagnostics missing or empty: $name"
        RC=1
    fi
done
grep -q 'DEBUG_LOWCMD_RESULT .*dropped=0 .*file_ok=1' "$SESS/publisher.log" || {
    log 'FATAL: debug LowCmd capture dropped rows or writer failed'; RC=1;
}
# 2026-12-10: the async hand-command writer must have drained everything.
grep -q 'HAND_TRACE_RESULT .*dropped=0 .*file_ok=1' "$SESS/publisher.log" || {
    log 'FATAL: hand_command_trace.csv async writer dropped rows or failed';
    RC=1;
}
TRACE=$SESS/hand_command_trace.csv
if [[ -s $TRACE ]]; then
    TRACE_HEADER=$(head -1 "$TRACE")
    TRACE_ROWS=$(( $(wc -l < "$TRACE") - 1 ))
    log "hand command trace: hand_command_trace.csv ($TRACE_ROWS rows)"
    for col in hand_mode r2_toggled authority handoff hand_phase side arm_mix \
               solved_vx_raw_m_s solved_wz_raw_rad_s \
               hand_request_vx_m_s hand_request_wz_rad_s \
               selected_vx selected_wz onnx_vx onnx_vy onnx_wz \
               rr_wheel_dq_target rl_wheel_dq_target; do
        [[ "$TRACE_HEADER" == *"$col"* ]] || {
            log "FATAL: hand_command_trace.csv is missing column $col"; RC=1;
        }
    done
    TRACE_AUTH=$(tail -n +2 "$TRACE" | cut -d, -f3 | sort -u | tr '\n' ' ')
    TRACE_PHASE=$(tail -n +2 "$TRACE" | cut -d, -f5 | sort -u | tr '\n' ' ')
    log "hand command trace authority seen: ${TRACE_AUTH:-<none>}"
    log "hand command trace hand_phase seen: ${TRACE_PHASE:-<none>}"
    [[ "$TRACE_AUTH" == *parking* || "$TRACE_AUTH" == *joystick* || \
       "$TRACE_AUTH" == *hand* ]] || {
        log 'WARN: no glide frame was logged (session never entered the glide)';
    }
    # 2026-12-10 (v4): R2 是唯一进入 Active 的入口；整场没按过 R2 时只记 WARN
    # （L0/L1/L2 本来就不按），但必须让人看见"本场没进过 Active"。
    # 2026-12-14 (V1.1-U): the parking columns are appended, so hand_mode /
    # r2_toggled are no longer at NF-1 / NF -- resolve them by header name.
    MODE_COL=$(head -1 "$TRACE" | tr ',' '\n' | grep -n '^hand_mode$' | cut -d: -f1)
    R2_COL=$(head -1 "$TRACE" | tr ',' '\n' | grep -n '^r2_toggled$' | cut -d: -f1)
    PARK_COL=$(head -1 "$TRACE" | tr ',' '\n' | grep -n '^parking_phase$' | cut -d: -f1)
    TRACE_MODE=$(tail -n +2 "$TRACE" | awk -F, -v c="${MODE_COL:-1}" '{print $c}' | sort -u | tr '\n' ' ')
    TRACE_R2=$(tail -n +2 "$TRACE" | awk -F, -v c="${R2_COL:-1}" '{s+=$c} END{print s+0}')
    TRACE_PARK=$(tail -n +2 "$TRACE" | awk -F, -v c="${PARK_COL:-0}" 'c>0{print $c}' | sort -u | tr '\n' ' ')
    log "hand command trace hand_mode seen: ${TRACE_MODE:-<none>} (r2 toggles=$TRACE_R2) parking_phase seen: ${TRACE_PARK:-<none>}"
    [[ "$TRACE_MODE" == *active* ]] || log 'INFO: hand_mode never active (default SHADOW; press R2 for ACTIVE) -- expected unless R2 was pressed'
    [[ -n "$TRACE_PARK" ]] || log 'WARN: no parking_phase values in the trace (V1.1-U loop never logged)'
else
    log "FATAL: hand_command_trace.csv missing or empty"; RC=1;
fi
grep -q 'DEBUG_POLICY_RESULT .*file_ok=1' "$SESS/publisher.log" || {
    log 'FATAL: debug policy capture writer failed'; RC=1;
}

sleep 5
kill -TERM "$MON" 2>/dev/null || true
pkill -TERM -f 'as2w_sdk2 low-capture' 2>/dev/null || true
pkill -TERM -f 'as2w_sdk2 low-protection' 2>/dev/null || true
wait "$MON" 2>/dev/null || true
log "monitoring done; artifacts:"
ls -la "$SESS" | tee -a "$LOG"
log "post-session analysis: convert $SESS/low_capture_fast.log with tools/low_sample_to_csv.py and"
log "  re-derive the field guard profile from low_capture_fast.log + debug_lowcmd.csv + debug_policy.csv."
log "  Zero-speed gates: measure max|wheel dq| in the 1 s before each accepted stepping exit / Y"
log "  and replace the 0.15 rad/s placeholders if the margin is unrealistic."
log "session complete (mode=$MODE rise_exit=$RISE_EXIT rc=$RC). Copy $SESS back to the workstation logs dir and append INDEX."
exit "$RC"
