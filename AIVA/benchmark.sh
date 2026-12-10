#!/usr/bin/env bash
# Start the AIVA eval dashboard (local Scorecard UI).
set -Eeuo pipefail

AIVA_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
AGI_ROOT="$(cd -- "$AIVA_DIR/.." && pwd)"
SCORECARD_DIR="$AGI_ROOT/diagnostic/scorecard"
DASHBOARD="$SCORECARD_DIR/dashboard/server.py"
PYTHON_BIN="${AIVA_PYTHON:-$AIVA_DIR/.venv/bin/python}"
if [[ ! -x "$PYTHON_BIN" ]]; then
  PYTHON_BIN="python3"
fi

usage() {
  cat <<'EOF'
Usage:
  AIVA/benchmark.sh [dashboard options]

Starts the eval dashboard (default: http://127.0.0.1:13530/).

Options are forwarded to dashboard/server.py, for example:
  --port 13530                 local port (default: 13530)
  --host 100.x.y.z --token S   expose on Tailscale IP (token required)

Tailscale (recommended, no dashboard token needed):
  python3 diagnostic/scorecard/dashboard/server.py --port 13530
  tailscale serve --bg http://127.0.0.1:13530
  tailscale serve status        # show URL
EOF
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  usage
  exit 0
fi

PORT="13530"
prev=""
for arg in "$@"; do
  case "$prev" in
    --port) PORT="$arg" ;;
  esac
  case "$arg" in
    --port=*) PORT="${arg#--port=}" ;;
  esac
  prev="$arg"
done
URL="http://127.0.0.1:${PORT}/"

if command -v xdg-open >/dev/null 2>&1; then
  (sleep 1 && xdg-open "$URL") >/dev/null 2>&1 &
else
  echo "Dashboard: $URL (xdg-open unavailable)"
fi

exec "$PYTHON_BIN" "$DASHBOARD" "$@"
