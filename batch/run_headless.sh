#!/usr/bin/env bash
# ============================================================================
# batch/run_headless.sh -- Headless v2 CLI launcher for sm_car_batch (Unix)
# ============================================================================

set -euo pipefail

ORIG_DIR="$(pwd)"
BATCH_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${BATCH_DIR}/.." && pwd)"

CONFIG_PATH=""
WORKERS_OVR=""
MODE_OVR=""
OUTMODE_OVR=""
OUTDIR_OVR=""
REBUILD_OVR=0
RESUME_OVR=0
ZIP_OVR=0
STOP_NOW_DIR=""
STOP_LAP_DIR=""

show_help() {
    cat <<'EOF'
sm_car Batch Simulation Toolkit v2 -- Headless CLI (Linux/macOS)

Usage:
  ./batch/run_headless.sh --config <config.json> [options]
  ./batch/run_headless.sh <config.json> [options]
  ./batch/run_headless.sh --stop-now <outputDir>
  ./batch/run_headless.sh --stop-lap <outputDir>

Options:
  --config <file>              Path to v2 JSON batch config
  --workers <N>                Override worker count (default: RAM/core-bounded)
  --mode <compiled|normal>     Execution mode (default: compiled)
  --output-mode <full|metrics> Output mode (default: from JSON)
  --output-dir <dir>           Override batch output directory
  --rebuild                    Force rebuild of compiled Rapid Accelerator target
  --resume                     Resume interrupted batch in outputDir
  --zip                        Create ZIP archive of outputs
  --stop-now <dir>             Drop stop_now.flag to halt active batch cleanly
  --stop-lap <dir>             Drop stop_lap.flag to finish current lap and stop
  -h, --help                   Show this help message
EOF
}

resolve_path() {
    local raw="$1"
    local default_base="${2:-$ORIG_DIR}"
    if [[ "$raw" = /* ]]; then
        printf '%s\n' "$raw"
    elif [[ -e "${ORIG_DIR}/${raw}" ]]; then
        printf '%s/%s\n' "$ORIG_DIR" "$raw"
    elif [[ -e "${ROOT_DIR}/${raw}" ]]; then
        printf '%s/%s\n' "$ROOT_DIR" "$raw"
    else
        printf '%s/%s\n' "$default_base" "$raw"
    fi
}

escape_ml() {
    printf '%s' "${1//\'/\'\'}"
}

write_stop_flag() {
    local target_dir
    target_dir="$(resolve_path "$1")"
    mkdir -p "$target_dir"
    date '+%Y-%m-%d %H:%M:%S' > "${target_dir}/${2}"
    echo "[batch] Wrote ${target_dir}/${2}"
}

find_matlab() {
    if [[ -n "${MATLAB_BIN:-}" && -x "${MATLAB_BIN}" ]]; then
        printf '%s\n' "${MATLAB_BIN}"
        return 0
    fi
    if [[ -n "${MATLAB_EXE:-}" && -x "${MATLAB_EXE}" ]]; then
        printf '%s\n' "${MATLAB_EXE}"
        return 0
    fi
    if command -v matlab >/dev/null 2>&1; then
        command -v matlab
        return 0
    fi
    local prev_nullglob
    prev_nullglob="$(shopt -p nullglob || true)"
    shopt -s nullglob
    local cands=(/usr/local/MATLAB/R*/bin/matlab /Applications/MATLAB_R*.app/bin/matlab)
    eval "$prev_nullglob"
    if [[ ${#cands[@]} -gt 0 ]]; then
        local cand
        while IFS= read -r cand; do
            if [[ -x "$cand" ]]; then
                printf '%s\n' "$cand"
                return 0
            fi
        done < <(printf '%s\n' "${cands[@]}" | sort -r)
    fi
    return 1
}

if [[ $# -eq 0 ]]; then
    show_help
    exit 0
fi

while [[ $# -gt 0 ]]; do
    case "$1" in
        -h|--help)
            show_help
            exit 0
            ;;
        --config)
            [[ $# -ge 2 ]] || { echo "[ERROR] --config requires a file path." >&2; exit 2; }
            CONFIG_PATH="$2"; shift 2
            ;;
        --workers)
            [[ $# -ge 2 ]] || { echo "[ERROR] --workers requires an integer." >&2; exit 2; }
            WORKERS_OVR="$2"; shift 2
            ;;
        --mode)
            [[ $# -ge 2 ]] || { echo "[ERROR] --mode requires 'compiled' or 'normal'." >&2; exit 2; }
            MODE_OVR="$2"; shift 2
            ;;
        --output-mode)
            [[ $# -ge 2 ]] || { echo "[ERROR] --output-mode requires 'full' or 'metrics'." >&2; exit 2; }
            OUTMODE_OVR="$2"; shift 2
            ;;
        --output-dir)
            [[ $# -ge 2 ]] || { echo "[ERROR] --output-dir requires a directory path." >&2; exit 2; }
            OUTDIR_OVR="$2"; shift 2
            ;;
        --rebuild)
            REBUILD_OVR=1; shift
            ;;
        --resume)
            RESUME_OVR=1; shift
            ;;
        --zip)
            ZIP_OVR=1; shift
            ;;
        --stop-now)
            [[ $# -ge 2 ]] || { echo "[ERROR] --stop-now requires a batch output directory." >&2; exit 2; }
            STOP_NOW_DIR="$2"; shift 2
            ;;
        --stop-lap)
            [[ $# -ge 2 ]] || { echo "[ERROR] --stop-lap requires a batch output directory." >&2; exit 2; }
            STOP_LAP_DIR="$2"; shift 2
            ;;
        -*)
            echo "[ERROR] Unknown option: $1" >&2
            exit 2
            ;;
        *)
            if [[ -n "$CONFIG_PATH" ]]; then
                echo "[ERROR] Unexpected extra argument: $1" >&2
                exit 2
            fi
            CONFIG_PATH="$1"; shift
            ;;
    esac
done

if [[ -n "$STOP_NOW_DIR" ]]; then
    write_stop_flag "$STOP_NOW_DIR" "stop_now.flag"
    exit 0
fi
if [[ -n "$STOP_LAP_DIR" ]]; then
    write_stop_flag "$STOP_LAP_DIR" "stop_lap.flag"
    exit 0
fi

if [[ -z "$CONFIG_PATH" ]]; then
    echo "[ERROR] Missing config file. Pass --config <file.json> or see --help." >&2
    exit 2
fi

CONFIG_ABS="$(resolve_path "$CONFIG_PATH")"
if [[ ! -f "$CONFIG_ABS" ]]; then
    echo "[ERROR] Config file not found: $CONFIG_ABS" >&2
    exit 2
fi

OVR_ARGS=""
if [[ -n "$WORKERS_OVR" ]]; then
    if [[ ! "$WORKERS_OVR" =~ ^[1-9][0-9]*$ ]]; then
        echo "[ERROR] --workers must be a positive integer." >&2
        exit 2
    fi
    OVR_ARGS="${OVR_ARGS}, 'workers', ${WORKERS_OVR}"
fi
if [[ -n "$MODE_OVR" ]]; then
    case "${MODE_OVR,,}" in
        compiled|normal) OVR_ARGS="${OVR_ARGS}, 'mode', '${MODE_OVR,,}'" ;;
        *) echo "[ERROR] --mode must be 'compiled' or 'normal'." >&2; exit 2 ;;
    esac
fi
if [[ -n "$OUTMODE_OVR" ]]; then
    case "${OUTMODE_OVR,,}" in
        full|metrics) OVR_ARGS="${OVR_ARGS}, 'outputMode', '${OUTMODE_OVR,,}'" ;;
        *) echo "[ERROR] --output-mode must be 'full' or 'metrics'." >&2; exit 2 ;;
    esac
fi
if [[ -n "$OUTDIR_OVR" ]]; then
    OUTDIR_ABS="$(resolve_path "$OUTDIR_OVR" "$ROOT_DIR")"
    OVR_ARGS="${OVR_ARGS}, 'outputDir', '$(escape_ml "$OUTDIR_ABS")'"
fi
[[ "$REBUILD_OVR" -eq 1 ]] && OVR_ARGS="${OVR_ARGS}, 'rebuild', true"
[[ "$RESUME_OVR" -eq 1 ]]  && OVR_ARGS="${OVR_ARGS}, 'resume', true"
[[ "$ZIP_OVR" -eq 1 ]]     && OVR_ARGS="${OVR_ARGS}, 'zipOutput', true"

MATLAB_CMD="$(find_matlab)" || {
    echo "[ERROR] Could not locate matlab binary. Add MATLAB/bin to PATH or set MATLAB_BIN." >&2
    exit 1
}

ML_CMD="addpath('$(escape_ml "$BATCH_DIR")'); sm_car_batch('$(escape_ml "$CONFIG_ABS")'${OVR_ARGS});"

export SM_CAR_HEADLESS=1
cd "$ROOT_DIR"
echo "[batch] MATLAB : $MATLAB_CMD"
echo "[batch] Config : $CONFIG_ABS"
exec "$MATLAB_CMD" -batch "$ML_CMD"
