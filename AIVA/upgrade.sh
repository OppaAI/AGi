#!/usr/bin/env bash
# upgrade.sh (AIVA) - SearXNG, llama.cpp and RustingStrata, all in Docker
# Usage: ./upgrade.sh [all|searxng|llama|rustingstrata]   (default: all)
#
# llama.cpp: pulls the official server image and recreates the aiva-brain
# container (the router on :8080) when a newer image exists. RustingStrata:
# pulls the repo, rebuilds its image from the repo Dockerfile, and recreates
# the strata container (:8081) when a newer image exists. Both keep the old
# container until the new one is healthy, then remove it (rollback on
# failure, same as SearXNG). Run AIVA/setup.sh first if a container does
# not exist yet — this script upgrades, it does not create.

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
AGI_ROOT_DIR="$(dirname -- "$SCRIPT_DIR")"

# ---------- CONFIG (edit me) ----------
# SearXNG (Docker)
SEARXNG_NAME="searxng"
SEARXNG_IMAGE="searxng/searxng:latest"
SEARXNG_PORT="8888:8080"

# llama.cpp (Docker) — the aiva-brain router container on :8080.
LLAMA_NAME="aiva-brain"
LLAMA_IMAGE="ghcr.io/ggml-org/llama.cpp:server-cuda"
LLAMA_PORT="8080"

# RustingStrata (Docker) — the optional second backend on :8081.
RUSTING_DIR="$HOME/RustingStrata"
RUSTING_NAME="strata"
RUSTING_IMAGE="rustingstrata"
RUSTING_PORT="8081"

# Seconds to wait for a recreated container's /health before rolling back.
# Model loads at startup can take a while; launch.sh waits 240s for the
# same endpoint, so this matches it.
HEALTH_TIMEOUT="${AIVA_HEALTH_TIMEOUT:-240}"
# --------------------------------------

# Docker group membership only applies on the next login, so fall back to
# sudo for this run when plain docker is not yet usable.
if docker info >/dev/null 2>&1; then
  DOCKER=(docker)
elif sudo docker info >/dev/null 2>&1; then
  DOCKER=(sudo docker)
else
  echo -e "\033[1;31m[error]\033[0m Docker is missing or not running. Install Docker and the NVIDIA Container Toolkit first (AIVA/install.sh does this)." >&2
  exit 1
fi

log()  { echo -e "\n\033[1;36m==> $*\033[0m"; }
warn() { echo -e "\033[1;33m[warn]\033[0m $*"; }
die()  { echo -e "\033[1;31m[error]\033[0m $*" >&2; exit 1; }

git_update() {   # git_update DIR -> pulls, prints old -> new
  local dir="$1"
  [ -d "$dir/.git" ] || { warn "$dir is not a git repo"; return 1; }
  cd "$dir"
  local old new
  old=$(git rev-parse --short HEAD)
  git pull --ff-only || return 1
  new=$(git rev-parse --short HEAD)
  if [ "$old" = "$new" ]; then log "already at $new"; else log "$old -> $new"; fi
}

# wait_container_healthy NAME HEALTH_URL TIMEOUT -> 0 when /health answers.
# Fails fast if the container stops while starting (bad image/flags), so a
# crash does not burn the whole timeout before the rollback.
wait_container_healthy() {
  local name="$1" url="$2" timeout="$3" waited=0
  while (( waited < timeout )); do
    if curl -fsS -o /dev/null "$url" 2>/dev/null; then return 0; fi
    if [[ "$("${DOCKER[@]}" inspect -f '{{.State.Running}}' "$name")" != "true" ]]; then
      warn "$name stopped while starting; see: ${DOCKER[*]} logs $name"
      return 1
    fi
    sleep 2; waited=$(( waited + 2 ))
  done
  warn "$name did not become healthy at $url within ${timeout}s"
  return 1
}

# rollback_container NAME -> drop the new container, restore the old one.
rollback_container() {
  local name="$1"
  warn "Rolling back $name"
  "${DOCKER[@]}" logs --tail 30 "$name" || true
  "${DOCKER[@]}" rm -f "$name" >/dev/null
  "${DOCKER[@]}" rename "$name-old" "$name"
  "${DOCKER[@]}" start "$name" >/dev/null
}

svc_searxng() {
  log "Upgrading SearXNG (Docker)"
  "${DOCKER[@]}" inspect "$SEARXNG_NAME" >/dev/null 2>&1 || { warn "container '$SEARXNG_NAME' not found"; return 1; }
  "${DOCKER[@]}" pull "$SEARXNG_IMAGE" || return 1

  local current latest
  current=$("${DOCKER[@]}" inspect -f '{{.Image}}' "$SEARXNG_NAME")
  latest=$("${DOCKER[@]}" image inspect -f '{{.Id}}' "$SEARXNG_IMAGE")
  if [ "$current" = "$latest" ]; then log "already on the latest image"; return 0; fi

  # reattach the existing volumes (keeps settings.yml)
  local mount_args=() m
  while IFS= read -r m; do
    [ -n "$m" ] && mount_args+=(-v "$m")
  done < <("${DOCKER[@]}" inspect -f \
    '{{range .Mounts}}{{if eq .Type "volume"}}{{.Name}}{{else}}{{.Source}}{{end}}:{{.Destination}}{{if not .RW}}:ro{{end}}{{println}}{{end}}' "$SEARXNG_NAME")
  [ "${#mount_args[@]}" -gt 0 ] || { warn "no mounts found, refusing to recreate it empty"; return 1; }

  "${DOCKER[@]}" stop "$SEARXNG_NAME" >/dev/null
  "${DOCKER[@]}" rename "$SEARXNG_NAME" "$SEARXNG_NAME-old"
  "${DOCKER[@]}" run -d --name "$SEARXNG_NAME" --restart unless-stopped \
    -p "$SEARXNG_PORT" "${mount_args[@]}" "$SEARXNG_IMAGE" >/dev/null

  local ok=false
  for _ in $(seq 1 20); do
    if curl -fsS -o /dev/null "http://localhost:${SEARXNG_PORT%%:*}/healthz"; then ok=true; break; fi
    sleep 1
  done

  if $ok; then
    log "SearXNG is healthy, removing old container"
    "${DOCKER[@]}" rm "$SEARXNG_NAME-old" >/dev/null
  else
    warn "SearXNG not healthy, rolling back"
    "${DOCKER[@]}" logs --tail 30 "$SEARXNG_NAME" || true
    "${DOCKER[@]}" rm -f "$SEARXNG_NAME" >/dev/null
    "${DOCKER[@]}" rename "$SEARXNG_NAME-old" "$SEARXNG_NAME"
    "${DOCKER[@]}" start "$SEARXNG_NAME" >/dev/null
    return 1
  fi
}

svc_llama() {
  log "Upgrading llama.cpp (Docker)"
  "${DOCKER[@]}" inspect "$LLAMA_NAME" >/dev/null 2>&1 || { warn "container '$LLAMA_NAME' not found — run AIVA/setup.sh first"; return 1; }
  "${DOCKER[@]}" pull "$LLAMA_IMAGE" || return 1

  local current latest
  current=$("${DOCKER[@]}" inspect -f '{{.Image}}' "$LLAMA_NAME")
  latest=$("${DOCKER[@]}" image inspect -f '{{.Id}}' "$LLAMA_IMAGE")
  if [ "$current" = "$latest" ]; then log "already on the latest image"; return 0; fi

  # The router preset lists model paths as absolute host paths
  # (/home/oppa-ai/AGi/models/...), so the models dir is mounted to that
  # exact path. Server flags mirror setup.sh and launch.sh.
  "${DOCKER[@]}" stop "$LLAMA_NAME" >/dev/null
  "${DOCKER[@]}" rename "$LLAMA_NAME" "$LLAMA_NAME-old"
  "${DOCKER[@]}" run -d --name "$LLAMA_NAME" --gpus all --restart unless-stopped \
    -p "127.0.0.1:$LLAMA_PORT:$LLAMA_PORT" \
    -v "$AGI_ROOT_DIR/models:/home/oppa-ai/AGi/models" \
    "$LLAMA_IMAGE" \
    --models-preset /home/oppa-ai/AGi/models/llama.cpp/llama-router.ini \
    --models-max 3 --models-memory-margin 512 \
    --reasoning-effort medium --port "$LLAMA_PORT" >/dev/null

  if wait_container_healthy "$LLAMA_NAME" "http://127.0.0.1:$LLAMA_PORT/health" "$HEALTH_TIMEOUT"; then
    log "llama.cpp is healthy, removing old container"
    "${DOCKER[@]}" rm "$LLAMA_NAME-old" >/dev/null
  else
    rollback_container "$LLAMA_NAME"
    return 1
  fi
}

svc_rustingstrata() {
  log "Upgrading RustingStrata (Docker)"
  git_update "$RUSTING_DIR" || return 1
  "${DOCKER[@]}" build -t "$RUSTING_IMAGE" "$RUSTING_DIR" || return 1

  # Optional backend: no container yet means nothing to recreate — the
  # image is built and ready; start it with the command setup.sh prints.
  "${DOCKER[@]}" inspect "$RUSTING_NAME" >/dev/null 2>&1 || { log "image built; no '$RUSTING_NAME' container to recreate (start it with the command AIVA/setup.sh prints)"; return 0; }

  local current latest
  current=$("${DOCKER[@]}" inspect -f '{{.Image}}' "$RUSTING_NAME")
  latest=$("${DOCKER[@]}" image inspect -f '{{.Id}}' "$RUSTING_IMAGE")
  if [ "$current" = "$latest" ]; then log "already on the latest image"; return 0; fi

  # Replay the old container's serve command (it carries the preset the
  # user chose); fall back to the default preset when it has none.
  local cmd_str old_cmd=()
  cmd_str=$("${DOCKER[@]}" inspect -f '{{range .Config.Cmd}}{{.}} {{end}}' "$RUSTING_NAME")
  if [ -n "${cmd_str// }" ]; then
    read -ra old_cmd <<< "$cmd_str"
  else
    old_cmd=(serve --preset /opt/agi/models/rustingstrata/agents-a1.toml --addr 0.0.0.0:8081)
  fi

  # Presets list model paths as /opt/agi/models/..., so that is the mount
  # target; /cache holds the calibration and compiled kernels.
  "${DOCKER[@]}" stop "$RUSTING_NAME" >/dev/null
  "${DOCKER[@]}" rename "$RUSTING_NAME" "$RUSTING_NAME-old"
  "${DOCKER[@]}" run -d --name "$RUSTING_NAME" --gpus all --restart unless-stopped \
    -p "127.0.0.1:$RUSTING_PORT:$RUSTING_PORT" \
    -v "$AGI_ROOT_DIR/models:/opt/agi/models" \
    -v "${XDG_CACHE_HOME:-$HOME/.cache}/rustingstrata:/cache" \
    -e XDG_CACHE_HOME=/cache \
    "$RUSTING_IMAGE" "${old_cmd[@]}" >/dev/null

  if wait_container_healthy "$RUSTING_NAME" "http://127.0.0.1:$RUSTING_PORT/health" "$HEALTH_TIMEOUT"; then
    log "RustingStrata is healthy, removing old container"
    "${DOCKER[@]}" rm "$RUSTING_NAME-old" >/dev/null
  else
    rollback_container "$RUSTING_NAME"
    return 1
  fi
}

main() {
  local target="${1:-all}" failed=()

  case "$target" in
    all)
      for s in searxng llama rustingstrata; do "svc_$s" || failed+=("$s"); done ;;
    searxng|llama|rustingstrata)
      "svc_$target" || failed+=("$target") ;;
    *) die "Usage: $0 [all|searxng|llama|rustingstrata]" ;;
  esac

  [ "${#failed[@]}" -eq 0 ] || warn "Failed: ${failed[*]}"
  log "Done."
}

main "$@"
