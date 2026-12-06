#!/usr/bin/env bash
# Calibration entry point: full RustingStrata sweep for one model preset.
# Protocol: diagnostic/scorecard/benchmarks/inference_perf/CALIBRATION.md
set -Eeuo pipefail

HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SCORECARD_DIR="$(cd -- "$HERE/../.." && pwd)"
AGI_ROOT="$(cd -- "$SCORECARD_DIR/../.." && pwd)"

usage() {
  cat <<'EOF'
Usage:
  benchmarks/inference_perf/calibrate.sh --model=<name> [calibrate.py options]

  Runs the full documented sweep (baseline -> chunk -> short -> spec ->
  n-gram -> MTP/draft -> vram -> device -> kv -> ctx) for one preset.
  <name> is the preset stem in AGi/models/rustingstrata/ (e.g. cyber-tiel).

  Examples:
    benchmarks/inference_perf/calibrate.sh --model=cyber-tiel
    benchmarks/inference_perf/calibrate.sh --model=caveling-2-mini --no-mtp \
        --draft-model /home/oppa-ai/Downloads/models/caveling-gsq-iq3s/dspark-Inkling-2-Mini-Q8_0.gguf
    benchmarks/inference_perf/calibrate.sh --model=occamy-ornith --dry-run

  Resume is automatic: finished labels are skipped, so re-running the same
  command continues after a crash. Presets are NOT modified; the winner is
  printed at the end for review before writing it into the .toml.
EOF
}

MODEL=""
ARGS=()
for a in "$@"; do
  case "$a" in
    --model=*) MODEL="${a#--model=}" ;;
    -h|--help) usage; exit 0 ;;
    *) ARGS+=("$a") ;;
  esac
done

if [[ -z "$MODEL" ]]; then usage; echo "error: --model=<preset-name> required" >&2; exit 1; fi

PRESET="$AGI_ROOT/models/rustingstrata/$MODEL.toml"
if [[ ! -f "$PRESET" ]]; then echo "error: no preset $PRESET" >&2; exit 1; fi

exec "$AGI_ROOT/AIVA/.venv/bin/python" \
  "$SCORECARD_DIR/benchmarks/inference_perf/calibrate.py" \
  --preset "$PRESET" "${ARGS[@]}"
