#!/usr/bin/env bash
# Manual native-runtime testing; delegates all evaluation to tools/rtb_native.py.
set -euo pipefail

usage() {
    cat <<'HELP'
Usage: bash tools/manual_test_native.sh existing|managed|windowed dry-run|diagnostic|full [native run options]

existing: target map already in Play, no leftover dynamic actors; never hot-switch maps (port 2000).
managed:  let the native launcher start an offscreen server (default port 11800).
windowed: owned visible game, cold-start target map for each attempt (port 11800).
dry-run:  inspect configuration only; does not connect to CARLA or run inference.
diagnostic: preflight, then run 20 scored ticks; NOT a completed route test.
full:     preflight, then run without diagnostic truncation (normal limits apply).

Defaults: --model transfuser_garage --scenes RTB099 --gpu 0 --follow-ego.
GPU defaults: maximum used 0 (disabled); minimum free 10240 MiB.
Managed expert_replay defaults to no rendering; camera models render offscreen.
Pass --model/--scenes/--gpu/--port and resource limits to override defaults.
The mode/action own --existing-carla, --windowed, --dry-run and --diagnostic-ticks.

Examples:
  bash tools/manual_test_native.sh existing dry-run --port 2000
  bash tools/manual_test_native.sh existing diagnostic --port 2000 --max-used-memory-mib 16384
  bash tools/manual_test_native.sh existing full --model transfuser_garage --scenes RTB099 --port 2000 --max-used-memory-mib 16384
  bash tools/manual_test_native.sh windowed full --scenes RTB004,RTB006 --gpu 1
  bash tools/manual_test_native.sh managed full --model sparsedrive_v2 --gpu 1 --port 11900

Full instructions: docs/USAGE.md
HELP
}

if [[ ${1:-} == --help || ${1:-} == -h ]]; then usage; exit 0; fi
if (( $# < 2 )); then usage >&2; exit 2; fi
rtb_mode=$1
rtb_action=$2
shift 2
case "$rtb_mode" in
    existing) rtb_port=2000; rtb_mode_args=(--existing-carla) ;;
    managed) rtb_port=11800; rtb_mode_args=() ;;
    windowed) rtb_port=11800; rtb_mode_args=(--windowed) ;;
    *) usage >&2; exit 2 ;;
esac
case "$rtb_action" in
    dry-run|full) rtb_ticks=0 ;;
    diagnostic) rtb_ticks=20 ;;
    *) usage >&2; exit 2 ;;
esac
for rtb_arg in "$@"; do
    case "$rtb_arg" in
        --existing-carla|--existing-carla=*|--windowed|--windowed=*|--dry-run|--dry-run=*|--diagnostic-ticks|--diagnostic-ticks=*)
            echo 'Select server mode and diagnostic/dry-run action using the first two arguments.' >&2
            exit 2 ;;
    esac
done
rtb_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd -- "$rtb_root"
rtb_command=(python3 -B "$rtb_root/tools/rtb_native.py" run
    --model transfuser_garage --scenes RTB099 --gpu 0 --port "$rtb_port"
    "$@" "${rtb_mode_args[@]}" --diagnostic-ticks "$rtb_ticks")
printf 'Preflight command: '; printf '%q ' "${rtb_command[@]}" --dry-run; printf '\n'
"${rtb_command[@]}" --dry-run
if [[ $rtb_action == dry-run ]]; then exit 0; fi
printf 'Starting %s test (%s CARLA): ' "$rtb_action" "$rtb_mode"
printf '%q ' "${rtb_command[@]}"; printf '\n'
exec "${rtb_command[@]}"
