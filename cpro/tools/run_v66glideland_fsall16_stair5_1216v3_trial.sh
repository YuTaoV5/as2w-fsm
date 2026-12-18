#!/usr/bin/env bash
# One bounded FIVE-strategy chain: strategies 1-4 = the operator-specified 1215
# four-in-one quartet, strategy 5 = v449 (L28/D6) unified walker (batch
# 1216_高起身_平地行走综合v3, tag 1216-flatstep5-v3, 2026-12-16).
#
#   A     = measured factory ai_stand_up tape, legs 200/4, wheels 0/0.5.        [策略0]
#   start = 策略4 FLATSTEP v9 stepping (57 obs / 16 act, legs 55/2, wheels 0/1,
#           LY/LX/RX live inside the 1.2 / 0.5 / 1.0 envelope). start again =
#           ReturnStand -> four-foot stand (zero-speed gate).
#   B     = gate-checked 策略1 Mode2 v6.4 low-PD rise (risev64m23000), zero
#           command, 0.5 s ReturnStand pre-phase, <= 10 s; 1 s later the glide
#           starts AUTOMATICALLY.
#   Y     = 策略3 landmode2 (<= 10 s) -> FixedStand 200/4 via a 0.4 s in-state
#           ramp; Y again = FixSquat.
#   HOLD L1 = 策略5 v449 (L28/D6) unified walker (342 = 6x57 newest-first + memory 4
#           / 16 act, legs 55/2, wheels 0/1, operator envelope 0.40/0.20/0.40,
#           NO time cap by default (0 = OFF; --stair-cap-seconds 5..30 re-enables);
#           operator/v3: FORCE entry (FixedStand stand gate bypassed)).
#           ONLY from 四足站定 or 策略4行走; WHILE HELD the model runs. The hold
#           request is kept while held (consumed only when acted on).
#   RELEASE L1 (or START) in 策略5 = wheels unstable/tilted: DIRECT ReturnStand 1.0 s;
#           otherwise stair brake -> ReturnStand -> FixedStand.
#   X     = emergency passive in any state.
#
# Every stage publishes its OWN kp/kd/qtarget in the same frame as the handover:
# no target/gain blend anywhere except the deliberate ReturnStand exit of the
# stepping state and the stair brake.
set -u
DEBUG=1
RISE_EXIT=descend
# STEPPING ENVELOPE (2026-11-27 field revision): **NO CLI NARROWING BY DEFAULT**
# (operator: "不要加限制"). The stepping state runs on the yaml envelope
# 0.8 / 0.45 / 0.8 so that lateral (LX -> vy) and yaw (RX -> wz) actually work --
# the 0.10/0/0 first-flight default silently locked both axes off.
# --flatstep-vx / --flatstep-vy / --flatstep-wz still exist for an explicit
# bounded flight (e.g. 0.10 / 0 / 0); `full` restores the yaml envelope.
STEP_VX=0.30
STEP_VY=0.15
STEP_WZ=0.30
FLATSTEP_CAP=""
STAIR_CAP=""
CHAIN_CAP=""
# 2026-12-16 (v3, operator): 0 = no FixedStand self-prone timeout (default,
# unlimited stress test); 0.5..7200 re-enables it.
STAND_HOLD=0
# 2026-12-16 (v3, operator "测试时间无限制"): the two session-level time
# backstops -- keep the session alive after a prone (A starts another cycle;
# X ends it) and never auto-stop on "A not pressed in 120 s". --stop-after-prone
# / --startup-a-wait-seconds N restore the 1215 bounded behavior.
KEEP_AFTER_PRONE=1
STARTUP_A_WAIT=0
PASS_THROUGH=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) DEBUG=1; shift ;;
        --no-debug) DEBUG=0; shift ;;
        --rise-exit) [[ $# -ge 2 ]] && RISE_EXIT=$2; shift 2 ;;
        --flatstep-vx|--vx-limit)
            [[ $# -ge 2 ]] || { echo 'FATAL: --vx-limit needs a value' >&2; exit 2; }
            if [[ $2 == full ]]; then STEP_VX=1.2; else STEP_VX=$2; fi; shift 2 ;;
        --flatstep-vy|--vy-limit)
            [[ $# -ge 2 ]] || { echo 'FATAL: --vy-limit needs a value' >&2; exit 2; }
            if [[ $2 == full ]]; then STEP_VY=0.5; else STEP_VY=$2; fi; shift 2 ;;
        --flatstep-wz|--wz-limit)
            [[ $# -ge 2 ]] || { echo 'FATAL: --wz-limit needs a value' >&2; exit 2; }
            if [[ $2 == full ]]; then STEP_WZ=1.0; else STEP_WZ=$2; fi; shift 2 ;;
        --glide-exit-wheel-dq|--flatstep-exit-wheel-dq)
            [[ $# -ge 2 ]] || { echo "FATAL: $1 needs a value" >&2; exit 2; }
            PASS_THROUGH+=("$1" "$2"); shift 2 ;;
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
        *) echo "FATAL: unexpected trial option: $1" >&2; exit 2 ;;
    esac
done
case "$RISE_EXIT" in
    descend|x|squat) ;;
    *) echo "FATAL: --rise-exit must be descend, x or squat" >&2; exit 2 ;;
esac
# 2026-12-11: NEVER hard-code a second build-dir name here. The session
# exports AS2W_BUILD; the fallback must match the 1211 install layout.
BUILD=${AS2W_BUILD:-build-v66glideland-fsall16-stair5-1216v3}
EXTRA=(--debug --rise-exit "$RISE_EXIT")
[[ $DEBUG == 0 ]] && EXTRA=(--rise-exit "$RISE_EXIT")
STEP_FLAGS=()
[[ -n "$STEP_VX" ]] && STEP_FLAGS+=(--vx-limit "$STEP_VX")
[[ -n "$STEP_VY" ]] && STEP_FLAGS+=(--vy-limit "$STEP_VY")
[[ -n "$STEP_WZ" ]] && STEP_FLAGS+=(--wz-limit "$STEP_WZ")
[[ -n "$FLATSTEP_CAP" ]] && STEP_FLAGS+=(--flatstep-cap-seconds "$FLATSTEP_CAP")
[[ -n "$STAIR_CAP" ]] && STEP_FLAGS+=(--stair-cap-seconds "$STAIR_CAP")
[[ -n "$CHAIN_CAP" ]] && STEP_FLAGS+=(--chain-cap-seconds "$CHAIN_CAP")
# 0 = OFF (unlimited); always passed so the compiled default cannot leak back.
STEP_FLAGS+=(--stand-hold-seconds "$STAND_HOLD")
if [[ $KEEP_AFTER_PRONE == 1 ]]; then
    STEP_FLAGS+=(--keep-after-prone)
else
    STEP_FLAGS+=(--stop-after-prone)
fi
STEP_FLAGS+=(--startup-a-wait-seconds "$STARTUP_A_WAIT")
if [[ ${#STEP_FLAGS[@]} -eq 0 ]]; then
    echo "STEPPING ENVELOPE: 策略4 default 1.2/0.5/1.0 (operator 2026-12-14; no CLI narrowing)"
else
    echo "STEPPING ENVELOPE: ${STEP_FLAGS[*]}"
fi
cd /root/as2w_deploy || exit 4
BIN="./$BUILD/deploy/robots/as2w/v66glideland_fsall16_stair5_1216v3/as2w_v66glideland_fsall16_stair5_1216v3_factory_publish"
# 2026-12-11 (14:12 incident): fail LOUDLY here if the build layout moved,
# instead of letting nice return 127 after the session already released ai.
[ -x "$BIN" ] || { echo "FATAL: publisher binary missing: $BIN (install the stair5-1216v3 build layout first)" >&2; exit 4; }
# 2026-12-08 (field fault): run the publisher at nice -5 so its DDS listener
# thread outranks the niced (-n 10) capture/protection monitors. Without this
# the listener was starved, DDS dropped samples and the publisher declared a
# false "stale LowState" fault mid-session.
printf 'GO\n' | nice -n -5 "$BIN" \
    models/risev64m23000/deploy.yaml config/r152_measured.map "${AS2W_ROBOT_NIC:-eth0}" \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    --glide-model models/mode2glide5000/deploy.yaml \
    --land-model models/landmode2/deploy.yaml \
    --flatstep-model models/fsall16_kd1/deploy.yaml \
    --stair-model models/v449/deploy.yaml \
    ${STEP_FLAGS[@]+"${STEP_FLAGS[@]}"} \
    ${PASS_THROUGH[@]+"${PASS_THROUGH[@]}"} \
    "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'V66GLIDELAND_FSALL16_STAIR5_1216V3_FACTORY_REMOTE_RC=%d\n' "$rc"
exit "$rc"
