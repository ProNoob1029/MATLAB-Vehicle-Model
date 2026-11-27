#!/usr/bin/env bash
# ============================================================================
# run_batch_headless.sh  —  Headless MATLAB batch launcher for SSVT_FSAE (Linux)
#
# Usage:
#   ./run_batch_headless.sh [path/to/batch_config.json]
#   ./run_batch_headless.sh --default
#
# If no JSON path is provided:
#   - On a desktop session with zenity or kdialog, opens a file picker dialog.
#   - In a pure terminal / SSH session, checks for ./batch_config.json or asks
#     whether to run the default sm_car_batch_sim() batch.
# ============================================================================

set -euo pipefail

ORIG_DIR="$(pwd)"
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

CONFIG_PATH=""
RUN_DEFAULT=0

for arg in "$@"; do
    case "$arg" in
        --default)
            RUN_DEFAULT=1
            ;;
        -h|--help)
            echo "Usage: ./run_batch_headless.sh [path/to/batch_config.json | --default]"
            exit 0
            ;;
        *)
            if [[ -z "$CONFIG_PATH" ]]; then
                if [[ "$arg" = /* ]]; then
                    CONFIG_PATH="$arg"
                else
                    CONFIG_PATH="$ORIG_DIR/$arg"
                fi
            fi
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
    MATLAB_CFG="${CONFIG_PATH//\'/\'\'}"
    MATLAB_CMD="sm_car_batch_sim('${MATLAB_CFG}');"
else
    if [[ "$RUN_DEFAULT" -eq 0 ]]; then
        read -r -p "No JSON selected. Run default sm_car_batch_sim() batch? [y/N]: " RUN_DEF
        if [[ ! "$RUN_DEF" =~ ^[Yy]$ ]]; then
            echo "Cancelled."
            exit 0
        fi
    fi
    MATLAB_CMD="sm_car_batch_sim();"
fi

echo ""
echo "============================================================================"
echo " SSVT_FSAE Headless Batch Runner (Linux)"
echo " Project : $ROOT_DIR"
echo " MATLAB  : $MATLAB_BIN"
if [[ -n "$CONFIG_PATH" ]]; then
    echo " Config  : $CONFIG_PATH"
else
    echo " Config  : (default_config inside sm_car_batch_sim.m)"
fi
echo " Tip     : Close MATLAB Desktop UI / heavy browsers for max RAM headroom."
echo "============================================================================"
echo ""

set +e
"$MATLAB_BIN" -batch "$MATLAB_CMD"
EXIT_CODE=$?
set -e

echo ""
echo "============================================================================"
if [[ "$EXIT_CODE" -eq 0 ]]; then
    echo " Headless batch finished cleanly (exit code 0)."
else
    echo " Headless batch exited with error code $EXIT_CODE."
fi
echo "============================================================================"

exit "$EXIT_CODE"
