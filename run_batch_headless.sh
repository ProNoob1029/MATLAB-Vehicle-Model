#!/usr/bin/env bash
# ============================================================================
# run_batch_headless.sh -- Headless MATLAB batch launcher & TUI (Linux)
#
# Usage:
#   ./run_batch_headless.sh [path/to/batch_config.json | --default] [options]
#
# Options:
#   --default         Run default sm_car_batch_sim() batch without prompting
#   --workers N       Override cfg.numWorkers (e.g. --workers 2 or 3 for rapid)
#   --rapid           Override cfg.simulationMode = 'rapid-accelerator'
#   --rebuild-rapid   Override cfg.rebuildRapidTarget = true
#   --no-zip          Override cfg.createZip = false
#   --clean-cache     Wipe unlocked persistent worker cache slots before launch
#   --log <file>      Tee live output to <file> as well as the terminal
#   --no-color        Disable ANSI terminal colors
#   -h, --help        Show this help message
# ============================================================================

set -euo pipefail

ORIG_DIR="$(pwd)"
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

CONFIG_PATH=""
RUN_DEFAULT=0
WORKERS_OVR=""
NO_ZIP=0
CLEAN_CACHE=0
RAPID_OVR=0
REBUILD_RAPID=0
NO_COLOR_FLAG=0
LOG_FILE=""

show_help() {
    cat <<'EOF'
SSVT_FSAE Headless Batch Runner (Linux)
Usage: ./run_batch_headless.sh [path/to/batch_config.json | --default] [options]

Options:
  --default         Run default sm_car_batch_sim() batch without prompting
  --workers N       Override cfg.numWorkers (1=serial, 2=Normal 16 GB, 3=Rapid 16 GB)
  --rapid           Enable Rapid Accelerator mode (cached compiled target)
  --rebuild-rapid   Force rebuild of cached Rapid Accelerator target(s)
  --no-zip          Skip creating the final .zip archive
  --clean-cache     Wipe unlocked persistent worker cache slots before launch
  --log <file>      Tee live output to <file> as well as the terminal
  --no-color        Disable ANSI terminal colors
  -h, --help        Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --default)
            RUN_DEFAULT=1
            shift
            ;;
        --no-zip)
            NO_ZIP=1
            shift
            ;;
        --clean-cache)
            CLEAN_CACHE=1
            shift
            ;;
        --rapid)
            RAPID_OVR=1
            shift
            ;;
        --rebuild-rapid)
            REBUILD_RAPID=1
            shift
            ;;
        --no-color)
            NO_COLOR_FLAG=1
            shift
            ;;
        --workers)
            if [[ $# -lt 2 ]]; then
                echo "[ERROR] --workers requires a numeric argument." >&2
                exit 1
            fi
            WORKERS_OVR="$2"
            shift 2
            ;;
        --log)
            if [[ $# -lt 2 ]]; then
                echo "[ERROR] --log requires a file path argument." >&2
                exit 1
            fi
            if [[ "$2" = /* ]]; then
                LOG_FILE="$2"
            else
                LOG_FILE="$ORIG_DIR/$2"
            fi
            shift 2
            ;;
        -h|--help)
            show_help
            exit 0
            ;;
        *)
            if [[ -z "$CONFIG_PATH" ]]; then
                if [[ "$1" = /* ]]; then
                    CONFIG_PATH="$1"
                else
                    CONFIG_PATH="$ORIG_DIR/$1"
                fi
            fi
            shift
            ;;
    esac
done

cd "$ROOT_DIR"

# Locate matlab binary (PATH first, then standard Linux install roots)
MATLAB_BIN=""
if command -v matlab >/dev/null 2>&1; then
    MATLAB_BIN="$(command -v matlab)"
else
    for pattern in "/usr/local/MATLAB/R*/bin/matlab" "/opt/MATLAB/R*/bin/matlab" "$HOME/MATLAB/R*/bin/matlab"; do
        # shellcheck disable=SC2086
        for cand in $pattern; do
            if [[ -x "$cand" ]]; then
                MATLAB_BIN="$cand"
            fi
        done
    done
fi

if [[ -z "$MATLAB_BIN" ]]; then
    echo "[ERROR] Could not find 'matlab' on PATH or in /usr/local/MATLAB, /opt/MATLAB, or ~/MATLAB." >&2
    exit 1
fi

# If no config path and not --default, offer GUI picker or interactive prompt
if [[ -z "$CONFIG_PATH" && "$RUN_DEFAULT" -eq 0 ]]; then
    PICK_DIR="$ROOT_DIR"
    if [[ ! -f "$ROOT_DIR/batch_config.json" && -d "$HOME/Downloads" ]]; then
        PICK_DIR="$HOME/Downloads"
    fi

    if [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
        if command -v zenity >/dev/null 2>&1; then
            CONFIG_PATH="$(zenity --file-selection \
                --title="Select sm_car batch_config.json (Cancel for default batch)" \
                --filename="$PICK_DIR/" \
                --file-filter="Batch Config JSON (*.json) | *.json" \
                --file-filter="All files | *" 2>/dev/null || true)"
        elif command -v kdialog >/dev/null 2>&1; then
            CONFIG_PATH="$(kdialog --title "Select sm_car batch_config.json (Cancel for default batch)" \
                --getopenfilename "$PICK_DIR" "Batch Config JSON (*.json)|All Files (*)" 2>/dev/null || true)"
        fi
    fi

    if [[ -z "$CONFIG_PATH" && -f "$ROOT_DIR/batch_config.json" ]]; then
        read -r -p "Use $ROOT_DIR/batch_config.json? [Y/n]: " USE_LOCAL
        if [[ -z "$USE_LOCAL" || "$USE_LOCAL" =~ ^[Yy]$ ]]; then
            CONFIG_PATH="$ROOT_DIR/batch_config.json"
        fi
    fi
fi

if [[ -n "$CONFIG_PATH" ]]; then
    if [[ ! -f "$CONFIG_PATH" ]]; then
        echo "[ERROR] Config file not found: $CONFIG_PATH" >&2
        exit 1
    fi
    CONFIG_PATH="$(cd "$(dirname "$CONFIG_PATH")" && pwd)/$(basename "$CONFIG_PATH")"
else
    if [[ "$RUN_DEFAULT" -eq 0 ]]; then
        read -r -p "No JSON selected. Run default sm_car_batch_sim() batch? [y/N]: " RUN_DEF
        if [[ ! "$RUN_DEF" =~ ^[Yy]$ ]]; then
            echo "Cancelled."
            exit 0
        fi
    fi
fi

# Enable ANSI colors only when stdout is a TTY and neither --no-color nor --log is set
if [[ "$NO_COLOR_FLAG" -eq 1 || -n "$LOG_FILE" || ! -t 1 ]]; then
    export BATCH_TUI_COLOR=0
else
    export BATCH_TUI_COLOR=1
fi

# Pre-flight system & config dashboard
HOST_NAME="$(hostname 2>/dev/null || echo 'linux')"
CPU_CORES="$(nproc 2>/dev/null || echo '?')"
RAM_INFO="unknown"
FREE_GB="999"
if [[ -r /proc/meminfo ]]; then
    MEM_TOT_KB="$(awk '/^MemTotal:/ {print $2}' /proc/meminfo)"
    MEM_AVAIL_KB="$(awk '/^MemAvailable:/ {print $2}' /proc/meminfo)"
    TOT_GB="$(awk -v k="$MEM_TOT_KB" 'BEGIN {printf "%.1f", k/1048576}')"
    FREE_GB="$(awk -v k="$MEM_AVAIL_KB" 'BEGIN {printf "%.1f", k/1048576}')"
    RAM_INFO="${FREE_GB} / ${TOT_GB} GB available"
fi

BATCH_LINE=""
EFF_W="${WORKERS_OVR:-1}"
EFF_MODE="normal"
[[ "$RAPID_OVR" -eq 1 ]] && EFF_MODE="rapid-accelerator"
if [[ -n "$CONFIG_PATH" ]] && command -v python3 >/dev/null 2>&1; then
    BATCH_META="$(python3 - "$CONFIG_PATH" "${WORKERS_OVR}" "$NO_ZIP" "$RAPID_OVR" <<'PY' 2>/dev/null || true
import json, sys
cfg = json.load(open(sys.argv[1]))
runs = cfg.get('runs') or cfg.get('maneuvers') or [None]*13
n_runs = len(runs) if isinstance(runs, list) else 1
w = int(sys.argv[2]) if sys.argv[2] else int(cfg.get('numWorkers', 1))
sm = 'rapid-accelerator' if sys.argv[4] == '1' else str(cfg.get('simulationMode', 'normal'))
fr = cfg.get('useFastRestart', True)
lm = cfg.get('lowMemoryMode', True)
zp = False if sys.argv[3] == '1' else cfg.get('createZip', True)
mv = cfg.get('matVersion', '-v7')
print(f"{w}|{sm}|{n_runs} run(s) | workers={w} | mode={sm} | fastRestart={fr} | lowMem={lm} | mat={mv} | zip={zp}")
PY
)"
    if [[ -n "$BATCH_META" ]]; then
        EFF_W="${BATCH_META%%|*}"
        REST_META="${BATCH_META#*|}"
        EFF_MODE="${REST_META%%|*}"
        BATCH_LINE="${REST_META#*|}"
    fi
fi

# Color helpers for Linux TTY dashboard
if [[ "$BATCH_TUI_COLOR" == "1" ]]; then
    C_DIM=$'\033[90m'; C_CYAN=$'\033[1;36m'; C_GRN=$'\033[1;32m'; C_YEL=$'\033[33m'; C_RED=$'\033[1;31m'; C_RST=$'\033[0m'
else
    C_DIM=""; C_CYAN=""; C_GRN=""; C_YEL=""; C_RED=""; C_RST=""
fi

echo ""
echo "${C_DIM}============================================================================${C_RST}"
echo "  ${C_CYAN}SSVT_FSAE Headless Batch Runner (Linux)${C_RST}"
echo "${C_DIM}----------------------------------------------------------------------------${C_RST}"
echo "  Host    : $HOST_NAME | CPU: ${CPU_CORES} threads | RAM: $RAM_INFO"
echo "${C_DIM}  Project : $ROOT_DIR${C_RST}"
echo "${C_DIM}  MATLAB  : $MATLAB_BIN${C_RST}"
if [[ -n "$CONFIG_PATH" ]]; then
    echo "  Config  : $CONFIG_PATH"
    [[ -n "$BATCH_LINE" ]] && echo "  ${C_CYAN}Batch   : $BATCH_LINE${C_RST}"
else
    echo "  ${C_CYAN}Config  : default_config (13 maneuvers) | workers=$EFF_W | mode=$EFF_MODE${C_RST}"
fi
PER_W_GB="4.5"
[[ "$EFF_MODE" == *rapid* ]] && PER_W_GB="3.5"
if awk -v f="$FREE_GB" -v w="$EFF_W" -v pw="$PER_W_GB" 'BEGIN {exit !(f < (1.5 + w * pw))}'; then
    NEED_GB="$(awk -v w="$EFF_W" -v pw="$PER_W_GB" 'BEGIN {printf "%.1f", 1.5 + w * pw}')"
    echo "  ${C_YEL}[WARN]  : Available RAM (${FREE_GB} GB) is below typical peak (~${NEED_GB} GB for ${EFF_W}w ${EFF_MODE}). Staggering/guards active.${C_RST}"
else
    echo "  ${C_GRN}Memory  : OK (sufficient available RAM headroom for launch)${C_RST}"
fi
echo "${C_DIM}============================================================================${C_RST}"
echo ""

# Build MATLAB command with optional CLI overrides
if [[ -n "$CONFIG_PATH" ]]; then
    MATLAB_CFG="${CONFIG_PATH//\'/\'\'}"
    if [[ -n "$WORKERS_OVR" || "$NO_ZIP" -eq 1 || "$CLEAN_CACHE" -eq 1 || "$RAPID_OVR" -eq 1 || "$REBUILD_RAPID" -eq 1 ]]; then
        MATLAB_CMD="cfg = jsondecode(fileread('${MATLAB_CFG}'));"
        [[ -n "$WORKERS_OVR" ]] && MATLAB_CMD="${MATLAB_CMD} cfg.numWorkers = ${WORKERS_OVR};"
        [[ "$NO_ZIP" -eq 1 ]] && MATLAB_CMD="${MATLAB_CMD} cfg.createZip = false;"
        [[ "$CLEAN_CACHE" -eq 1 ]] && MATLAB_CMD="${MATLAB_CMD} cfg.cleanWorkerCache = true;"
        [[ "$RAPID_OVR" -eq 1 ]] && MATLAB_CMD="${MATLAB_CMD} cfg.simulationMode = 'rapid-accelerator';"
        [[ "$REBUILD_RAPID" -eq 1 ]] && MATLAB_CMD="${MATLAB_CMD} cfg.rebuildRapidTarget = true;"
        MATLAB_CMD="${MATLAB_CMD} sm_car_batch_sim(cfg);"
    else
        MATLAB_CMD="sm_car_batch_sim('${MATLAB_CFG}');"
    fi
else
    if [[ -n "$WORKERS_OVR" || "$NO_ZIP" -eq 1 || "$CLEAN_CACHE" -eq 1 || "$RAPID_OVR" -eq 1 || "$REBUILD_RAPID" -eq 1 ]]; then
        MATLAB_CMD="cfg = struct();"
        [[ -n "$WORKERS_OVR" ]] && MATLAB_CMD="${MATLAB_CMD} cfg.numWorkers = ${WORKERS_OVR};"
        [[ "$NO_ZIP" -eq 1 ]] && MATLAB_CMD="${MATLAB_CMD} cfg.createZip = false;"
        [[ "$CLEAN_CACHE" -eq 1 ]] && MATLAB_CMD="${MATLAB_CMD} cfg.cleanWorkerCache = true;"
        [[ "$RAPID_OVR" -eq 1 ]] && MATLAB_CMD="${MATLAB_CMD} cfg.simulationMode = 'rapid-accelerator';"
        [[ "$REBUILD_RAPID" -eq 1 ]] && MATLAB_CMD="${MATLAB_CMD} cfg.rebuildRapidTarget = true;"
        MATLAB_CMD="${MATLAB_CMD} sm_car_batch_sim(cfg);"
    else
        MATLAB_CMD="sm_car_batch_sim();"
    fi
fi

START_TS="$(date +%s)"
set +e
if [[ -n "$LOG_FILE" ]]; then
    echo "[log] Mirroring output to: $LOG_FILE"
    "$MATLAB_BIN" -batch "$MATLAB_CMD" 2>&1 | tee "$LOG_FILE"
    EXIT_CODE="${PIPESTATUS[0]}"
else
    "$MATLAB_BIN" -batch "$MATLAB_CMD"
    EXIT_CODE=$?
fi
set -e

END_TS="$(date +%s)"
ELAPSED=$((END_TS - START_TS))
ELAPSED_MIN=$((ELAPSED / 60))
ELAPSED_REM=$((ELAPSED % 60))

echo ""
echo "============================================================================"
if [[ "$EXIT_CODE" -eq 0 ]]; then
    echo "  Headless batch finished cleanly (exit code 0) in ${ELAPSED_MIN}m ${ELAPSED_REM}s."
else
    echo "  Headless batch exited with error code $EXIT_CODE after ${ELAPSED_MIN}m ${ELAPSED_REM}s."
fi
echo "============================================================================"

exit "$EXIT_CODE"
