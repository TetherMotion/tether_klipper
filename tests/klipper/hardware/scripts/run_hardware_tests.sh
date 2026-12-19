#!/usr/bin/env bash
# KLIPPY-074 hardware validation campaign — opt-in runner.
#
# This script is NOT registered with ctest and is NOT run by CI.  It
# requires real hardware (or the klipper_posdrive_sim device backend) and
# is invoked manually:
#
#   tests/klipper/hardware/scripts/run_hardware_tests.sh --list
#   tests/klipper/hardware/scripts/run_hardware_tests.sh all \
#       --mcu serial:/dev/ttyACM0:250000 \
#       --device tcp:127.0.0.1:3777
#   tests/klipper/hardware/scripts/run_hardware_tests.sh mcu-firmware \
#       --mcu serial:/dev/ttyACM0:250000
#
# Groups (KLIPPER-PLAN.md section 25.7):
#   mcu-firmware      upstream MCU firmware control test
#   device-backend    Tether device backend test
#   homing-probe      homing/probing validation
#   multi-mcu         multi-MCU validation
#   motion-soak       motion soak
#   io-validation     I/O validation
#   fault-injection   fault injection
#   host-path         tether_klippy host path (upstream firmware or
#                     klipper_posdrive_sim device backend)
#
# Results land in tests/klipper/hardware/results/*.json and are
# summarized into tests/klipper/hardware/LAST_RUN.md (pass --no-log to
# skip the LAST_RUN update).
#
# Environment overrides:
#   KLIPPY_HW_PYTHON   python interpreter (default: python3)
#   KLIPPY_HW_MCU      default --mcu spec (default serial:/dev/ttyACM0:250000)
#   KLIPPY_HW_DEVICE   default --device spec (default tcp:127.0.0.1:3777)
#   KLIPPY_HW_MCU2     secondary MCU spec for multi-mcu

set -u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HW_DIR="$(cd "$HERE/.." && pwd)"
PY="${KLIPPY_HW_PYTHON:-python3}"
MCU="${KLIPPY_HW_MCU:-serial:/dev/ttyACM0:250000}"
DEVICE="${KLIPPY_HW_DEVICE:-tcp:127.0.0.1:3777}"
MCU2="${KLIPPY_HW_MCU2:-serial:/dev/ttyACM1:250000}"
LOG=1
DURATION=60
BACKEND=""
EXTRA_SETS=()

usage() {
    sed -n '2,40p' "$0" | sed 's/^# \{0,1\}//'
}

GROUP=""
POSITIONAL=()
while [ $# -gt 0 ]; do
    case "$1" in
        --list|-l) GROUP="list"; shift ;;
        --no-log) LOG=0; shift ;;
        --mcu) MCU="$2"; shift 2 ;;
        --device) DEVICE="$2"; shift 2 ;;
        --mcu2) MCU2="$2"; shift 2 ;;
        --duration) DURATION="$2"; shift 2 ;;
        --set) EXTRA_SETS+=("--set" "$2"); shift 2 ;;
        --backend) BACKEND="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        -*) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
        *) POSITIONAL+=("$1"); shift ;;
    esac
done

if [ "${#POSITIONAL[@]}" -gt 0 ]; then
    GROUP="${POSITIONAL[0]}"
fi

ALL_GROUPS="mcu-firmware device-backend homing-probe multi-mcu motion-soak io-validation fault-injection host-path"

run_group() {
    local g="$1"; shift
    local script="$HERE/scenario_${g//-/_}.py"
    if [ ! -f "$script" ]; then
        echo "== $g: MISSING script $script ==" | tee -a "$LOGFILE"
        return 1
    fi
    echo "== $g ==" | tee -a "$LOGFILE"
    case "$g" in
        multi-mcu)
            "$PY" "$script" --transport1 "$MCU" --transport2 "$MCU2" \
                "$@" 2>&1 | tee -a "$LOGFILE"
            ;;
        motion-soak)
            "$PY" "$script" --transport "$MCU" --duration "$DURATION" \
                "$@" 2>&1 | tee -a "$LOGFILE"
            ;;
        fault-injection)
            "$PY" "$script" --transport "$MCU" "$@" 2>&1 | tee -a "$LOGFILE"
            ;;
        host-path)
            # Drives tether_klippy itself; backend selectable via
            # --backend upstream|device (default device = posdrive sim).
            local backend_args=()
            [ -n "$BACKEND" ] && backend_args=("--backend" "$BACKEND")
            "$PY" "$script" "${backend_args[@]}" "$@" 2>&1 | tee -a "$LOGFILE"
            ;;
        device-backend|io-validation)
            # These target the Tether device backend (default: klipper_posdrive_sim).
            "$PY" "$script" --transport "$DEVICE" "${EXTRA_SETS[@]}" \
                "$@" 2>&1 | tee -a "$LOGFILE"
            ;;
        *)
            "$PY" "$script" --transport "$MCU" "${EXTRA_SETS[@]}" \
                "$@" 2>&1 | tee -a "$LOGFILE"
            ;;
    esac
}

# --list -------------------------------------------------------------------
if [ "$GROUP" = "list" ] || [ -z "$GROUP" ]; then
    cat <<EOF
KLIPPY-074 hardware validation groups (opt-in, not in CI):
EOF
    for g in $ALL_GROUPS; do
        printf "  %-16s %s\n" "$g" "$HERE/scenario_${g//-/_}.py"
    done
    cat <<EOF

Defaults: MCU=$MCU  DEVICE=$DEVICE  MCU2=$MCU2
Override with --mcu/--device/--mcu2, or env KLIPPY_HW_MCU/_DEVICE/_MCU2.
EOF
    [ "$GROUP" = "list" ] && exit 0
    echo "No group selected; rerun with a group name or 'all'." >&2
    exit 2
fi

mkdir -p "$HW_DIR/results"
# --no-log: still run groups but discard the LAST_RUN.md transcript.
if [ "$LOG" -eq 1 ]; then
    LOGFILE="$HW_DIR/LAST_RUN.md"
else
    LOGFILE=/dev/null
fi
{
    echo "# LAST_RUN — KLIPPY-074 hardware validation"
    echo
    echo "Date: $(date -Is 2>/dev/null || date)"
    echo "Host: $(uname -a 2>/dev/null || echo unknown)"
    echo
    echo "| Group | Script | Transport | Result |"
    echo "|---|---|---|---|"
} > "$LOGFILE"

FAILED=0
# NB: named RUN_GROUPS, not GROUPS — some environments export a
# readonly GROUPS array that would silently swallow the assignment.
if [ "$GROUP" = "all" ]; then
    RUN_GROUPS="$ALL_GROUPS"
else
    RUN_GROUPS="$GROUP"
fi

for g in $RUN_GROUPS; do
    run_group "$g"
    rc=$?
    if [ $rc -ne 0 ]; then
        FAILED=1
        local_t="$MCU"
        case "$g" in device-backend|io-validation) local_t="$DEVICE" ;; esac
        echo "| $g | scenario_${g//-/_}.py | $local_t | FAIL (rc=$rc) |" >> "$LOGFILE"
    else
        local_t="$MCU"
        case "$g" in device-backend|io-validation) local_t="$DEVICE" ;; esac
        echo "| $g | scenario_${g//-/_}.py | $local_t | see results/${g}.json |" >> "$LOGFILE"
    fi
done

echo >> "$LOGFILE"
echo "Per-check detail: results/*.json (regenerated each run)." >> "$LOGFILE"

if [ "$FAILED" -ne 0 ]; then
    echo "campaign finished with FAILURES — see $LOGFILE" >&2
    exit 1
fi
echo "campaign finished — see $LOGFILE"
exit 0
