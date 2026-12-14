#!/usr/bin/env bash
# upgrade.sh (AIVA) - SearXNG, llama.cpp, RustingStrata (Docker) + MossInfer (native)
# Usage: ./upgrade.sh [all|searxng|llama|rustingstrata|mossinfer]   (default: all)
# Old versions are removed after a successful upgrade (disk space): old
# *-old containers, superseded images, dangling images and build cache;
# volumes and intentionally stopped containers are never touched.
#
# llama.cpp: pulls the official server image and recreates the aiva-brain
# container (the router on :9931) when a newer image exists. RustingStrata:
# pulls the repo, rebuilds its image from the repo Dockerfile, and recreates
# the strata container (:8080) when a newer image exists. Both keep the old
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

# llama.cpp (Docker) — the aiva-brain router container on :9931
# (host; 8080 inside the container).
LLAMA_NAME="aiva-brain"
LLAMA_IMAGE="ghcr.io/ggml-org/llama.cpp:server-cuda"
LLAMA_PORT="9931"

# RustingStrata (Docker) — the optional second backend. The host port
# follows AIVA_STRATA_PORT (AIVA/.env); when recreating an existing
# container, svc_rustingstrata preserves the port it was published on.
RUSTING_DIR="$HOME/RustingStrata"
RUSTING_REPO="https://github.com/RustingStudio/RustingStrata.git"
RUSTING_BRANCH="main"
RUSTING_NAME="strata"
RUSTING_IMAGE="rustingstrata"
RUSTING_PORT="${AIVA_STRATA_PORT:-8080}"
# GPU pinning, mirroring setup.sh: brain on the display GPU 0, Strata alone
# on GPU 1. --gpus all let both backends default to CUDA device 0 and OOM
# each other (and freeze the desktop) when started in the same session.
AIVA_BRAIN_GPU_DEVICE="${AIVA_BRAIN_GPU_DEVICE:-0}"
AIVA_STRATA_GPU_DEVICE="${AIVA_STRATA_GPU_DEVICE:-1}"

# Seconds to wait for a recreated container's /health before rolling back.
# Model loads at startup can take a while; launch.sh waits 240s for the
# same endpoint, so this matches it.
HEALTH_TIMEOUT="${AIVA_HEALTH_TIMEOUT:-240}"

# MossInfer (native release tarball; no official Docker image) — the
# MOSS-Image painting sidecar (moss-server) used by Project-AGi/imaging.
# Installed under ~/mossinfer/, with ~/mossinfer/current pointing at the
# live version; previous mossinfer-* dirs are deleted after a verified
# install. Point imaging at it with
# MOSS_PAINT_SERVER_BIN=$HOME/mossinfer/current/bin/moss-server
MOSSINFER_DIR="$HOME/mossinfer"
MOSSINFER_REPO="AIGCPP/mossimage.cpp"
# --------------------------------------

# Docker group membership only applies on the next login, so fall back to
# sudo for this run when plain docker is not yet usable.
case "${1:-all}" in
  all|searxng|llama|rustingstrata|mossinfer) ;;
  *) echo "Usage: $0 [all|searxng|llama|rustingstrata|mossinfer]" >&2; exit 1 ;;
esac
DOCKER=()
if docker info >/dev/null 2>&1; then
  DOCKER=(docker)
elif sudo docker info >/dev/null 2>&1; then
  DOCKER=(sudo docker)
elif [ "${1:-all}" != "mossinfer" ]; then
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

# git_sync DIR URL BRANCH -> pulls an existing checkout, or clones a shallow
# one when the build context was removed (e.g. a Docker-only machine where the
# native checkout is no longer kept). The Dockerfile builds inside the image,
# so a source-only checkout is all `docker build` needs.
git_sync() {
  local dir="$1" url="$2" branch="$3"
  if [ -d "$dir/.git" ]; then
    git_update "$dir" || return 1
    return 0
  fi
  [ ! -e "$dir" ] || { warn "$dir exists but is not a Git checkout; move it aside and retry"; return 1; }
  log "cloning $url -> $dir"
  git clone --depth 1 --branch "$branch" "$url" "$dir" || return 1
}

# wait_container_healthy NAME HEALTH_URL TIMEOUT -> 0 when /health answers.
# Fails fast if the container stops while starting (bad image/flags), so a
# crash does not burn the whole timeout before the rollback. Each request
# is capped so a stalled response cannot block container-state checks.
wait_container_healthy() {
  local name="$1" url="$2" timeout="$3" started=$SECONDS remaining max_wait
  while true; do
    remaining=$(( timeout - (SECONDS - started) ))
    if (( remaining <= 0 )); then break; fi
    if (( remaining < 10 )); then max_wait=$remaining; else max_wait=10; fi
    if (( max_wait < 1 )); then max_wait=1; fi
    if curl -fsS -o /dev/null --max-time "$max_wait" "$url" 2>/dev/null; then return 0; fi
    if [[ "$("${DOCKER[@]}" inspect -f '{{.State.Running}}' "$name")" != "true" ]]; then
      warn "$name stopped while starting; see: ${DOCKER[*]} logs $name"
      return 1
    fi
    sleep 2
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

# cleanup_docker [OLD_IMAGE_ID] -> reclaim disk after a successful
# upgrade: remove leftover *-old containers, the superseded image,
# dangling images and build cache. Never volumes, never other stopped
# containers (aiva-brain/strata are intentionally stopped between runs).
cleanup_docker() {
  local old_image="${1:-}" name
  [ "${#DOCKER[@]}" -gt 0 ] || return 0
  for name in "$SEARXNG_NAME-old" "$LLAMA_NAME-old" "$RUSTING_NAME-old"; do
    if "${DOCKER[@]}" inspect "$name" >/dev/null 2>&1; then
      log "Removing old container $name"
      "${DOCKER[@]}" rm -f "$name" >/dev/null || true
    fi
  done
  if [ -n "$old_image" ]; then
    "${DOCKER[@]}" image rm "$old_image" >/dev/null 2>&1 || true
  fi
  "${DOCKER[@]}" image prune -f >/dev/null 2>&1 || true
  "${DOCKER[@]}" builder prune -f >/dev/null 2>&1 || true
}

svc_searxng() {
  log "Upgrading SearXNG (Docker)"
  "${DOCKER[@]}" inspect "$SEARXNG_NAME" >/dev/null 2>&1 || { warn "container '$SEARXNG_NAME' not found"; return 1; }
  local current latest
  current=$("${DOCKER[@]}" inspect -f '{{.Image}}' "$SEARXNG_NAME")
  "${DOCKER[@]}" pull "$SEARXNG_IMAGE" || return 1
  latest=$("${DOCKER[@]}" image inspect -f '{{.Id}}' "$SEARXNG_IMAGE")
  if [ "$current" = "$latest" ]; then log "already on the latest image"; cleanup_docker; return 0; fi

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
    log "SearXNG is healthy, removing old container and image"
    "${DOCKER[@]}" rm "$SEARXNG_NAME-old" >/dev/null
    cleanup_docker "$current"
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
  local current latest
  current=$("${DOCKER[@]}" inspect -f '{{.Image}}' "$LLAMA_NAME")
  "${DOCKER[@]}" pull "$LLAMA_IMAGE" || return 1
  latest=$("${DOCKER[@]}" image inspect -f '{{.Id}}' "$LLAMA_IMAGE")
  if [ "$current" = "$latest" ]; then log "already on the latest image"; cleanup_docker; return 0; fi

  # The router preset lists model paths as absolute host paths
  # (/home/oppa-ai/AGi/models/...), so the models dir is mounted to that
  # exact path. The checkout's models/ entries are symlinks to the real
  # weight dirs; mount those too or the links dangle inside the
  # container. Server flags mirror setup.sh and launch.sh. --restart no
  # keeps the GPUs free between sessions; launch.sh starts the stopped
  # container and stops it again on exit.
  local was_running=false
  if [[ "$("${DOCKER[@]}" inspect -f '{{.State.Running}}' "$LLAMA_NAME")" == "true" ]]; then
    was_running=true
  fi
  local mount_args=(-v "$AGI_ROOT_DIR/models:/home/oppa-ai/AGi/models")
  if [ -d /opt/agi/models ]; then mount_args+=(-v /opt/agi/models:/opt/agi/models:ro); fi
  if [ -d "$HOME/Downloads" ]; then mount_args+=(-v "$HOME/Downloads:$HOME/Downloads:ro"); fi
  # Refuse to proceed when a stale backup is present: rename would fail
  # after the stop below, and the rollback would then delete the working
  # original while restoring the stale backup.
  if "${DOCKER[@]}" inspect "$LLAMA_NAME-old" >/dev/null 2>&1; then
    warn "backup container '$LLAMA_NAME-old' already exists — a previous upgrade may have been interrupted. Inspect it ('${DOCKER[*]} logs $LLAMA_NAME-old'), remove it ('${DOCKER[*]} rm $LLAMA_NAME-old'), and rerun."
    return 1
  fi
  "${DOCKER[@]}" stop "$LLAMA_NAME" >/dev/null || return 1
  "${DOCKER[@]}" rename "$LLAMA_NAME" "$LLAMA_NAME-old" || return 1
  "${DOCKER[@]}" run -d --name "$LLAMA_NAME" --gpus "\"device=$AIVA_BRAIN_GPU_DEVICE\"" --restart no \
    -p "127.0.0.1:$LLAMA_PORT:8080" \
    "${mount_args[@]}" \
    "$LLAMA_IMAGE" \
    --models-preset /home/oppa-ai/AGi/models/llama.cpp/llama-router.ini \
    --models-max 3 --models-memory-margin 512 \
    --reasoning-effort medium --port 8080 >/dev/null

  if wait_container_healthy "$LLAMA_NAME" "http://127.0.0.1:$LLAMA_PORT/health" "$HEALTH_TIMEOUT"; then
    log "llama.cpp is healthy, removing old container and image"
    "${DOCKER[@]}" rm "$LLAMA_NAME-old" >/dev/null
    cleanup_docker "$current"
  else
    # Only roll back when the rename actually happened; otherwise the
    # original is untouched (still stopped) and there is nothing to restore.
    if "${DOCKER[@]}" inspect "$LLAMA_NAME-old" >/dev/null 2>&1; then
      rollback_container "$LLAMA_NAME"
    else
      warn "no backup container to restore (rename never completed); original untouched"
    fi
    if ! $was_running; then "${DOCKER[@]}" stop "$LLAMA_NAME" >/dev/null || true; fi
    return 1
  fi
  if ! $was_running; then
    log "aiva-brain was stopped before the upgrade; leaving it stopped (GPUs free)"
    "${DOCKER[@]}" stop "$LLAMA_NAME" >/dev/null
  fi
}

svc_rustingstrata() {
  log "Upgrading RustingStrata (Docker)"
  local old_image=""
  old_image=$("${DOCKER[@]}" image inspect -f '{{.Id}}' "$RUSTING_IMAGE" 2>/dev/null || true)
  git_sync "$RUSTING_DIR" "$RUSTING_REPO" "$RUSTING_BRANCH" || return 1
  "${DOCKER[@]}" build -t "$RUSTING_IMAGE" "$RUSTING_DIR" || return 1

  # Optional backend: no container yet means nothing to recreate — the
  # image is built and ready; start it with the command setup.sh prints.
  if ! "${DOCKER[@]}" inspect "$RUSTING_NAME" >/dev/null 2>&1; then
    log "image built; no '$RUSTING_NAME' container to recreate (start it with the command AIVA/setup.sh prints)"
    local rebuilt=""
    rebuilt=$("${DOCKER[@]}" image inspect -f '{{.Id}}' "$RUSTING_IMAGE" 2>/dev/null || true)
    if [ -n "$old_image" ] && [ "$old_image" != "$rebuilt" ]; then cleanup_docker "$old_image"; else cleanup_docker; fi
    return 0
  fi

  local current latest
  current=$("${DOCKER[@]}" inspect -f '{{.Image}}' "$RUSTING_NAME")
  latest=$("${DOCKER[@]}" image inspect -f '{{.Id}}' "$RUSTING_IMAGE")
  if [ "$current" = "$latest" ]; then
    log "already on the latest image"
    if [ -n "$old_image" ] && [ "$old_image" != "$latest" ]; then cleanup_docker "$old_image"; else cleanup_docker; fi
    return 0
  fi

  # Replay the old container's serve command (it carries the preset the
  # user chose); fall back to the default preset when it has none.
  # Config.Cmd is a JSON array: decode it losslessly so preset paths
  # with spaces survive as single arguments.
  local old_cmd=()
  mapfile -t old_cmd < <("${DOCKER[@]}" inspect -f '{{json .Config.Cmd}}' "$RUSTING_NAME" \
    | python3 -c 'import json,sys; print("\n".join(json.loads(sys.stdin.read() or "null") or []))') || old_cmd=()
  if [ "${#old_cmd[@]}" -eq 0 ]; then
    old_cmd=(serve --preset /opt/agi/models/rustingstrata/inkling-2-mini.toml --addr 0.0.0.0:8080)
  fi
  # Preserve the existing container's published host port (AIVA/.env may
  # set AIVA_STRATA_PORT to something other than the 8080 default, and this
  # script does not source .env); recreating on the default would strand
  # launch.sh health-checking a port nothing listens on.
  local existing_port=""
  existing_port=$("${DOCKER[@]}" inspect -f '{{json .HostConfig.PortBindings}}' "$RUSTING_NAME" 2>/dev/null \
    | python3 -c 'import json,sys; d=json.load(sys.stdin) or {}; b=next(iter(d.values()),[]); print(b[0].get("HostPort","") if b else "")' 2>/dev/null || true)
  if [[ "$existing_port" =~ ^[0-9]+$ ]]; then RUSTING_PORT="$existing_port"; fi
  # Normalize a replayed --addr to the current port (older containers
  # may carry the previous default).
  local i
  for i in "${!old_cmd[@]}"; do
    case "${old_cmd[$i]}" in
      --addr=*) old_cmd[$i]="--addr=0.0.0.0:$RUSTING_PORT" ;;
      0.0.0.0:*|127.0.0.1:*) old_cmd[$i]="0.0.0.0:$RUSTING_PORT" ;;
    esac
  done

  # The repo presets mount where --preset points; presets reference weights
  # via the checkout's models/ symlinks (/home/oppa-ai/AGi/models/<dir>/...),
  # so that tree mounts at its host path plus the real weight dirs behind
  # the links (mounting the links over /opt/agi/models would shadow the real
  # weights or loop). /cache holds calibration and compiled kernels.
  # --restart no keeps the GPUs free between sessions.
  local was_running=false
  if [[ "$("${DOCKER[@]}" inspect -f '{{.State.Running}}' "$RUSTING_NAME")" == "true" ]]; then
    was_running=true
  fi
  local strata_mounts=(-v "$AGI_ROOT_DIR/models/rustingstrata:/opt/agi/models/rustingstrata"
                       -v "$AGI_ROOT_DIR/models:/home/oppa-ai/AGi/models"
                       -v "${XDG_CACHE_HOME:-$HOME/.cache}/rustingstrata:/cache")
  if [ -d /opt/agi/models ]; then strata_mounts+=(-v /opt/agi/models:/opt/agi/models); fi
  if [ -d "$HOME/Downloads/models" ]; then strata_mounts+=(-v "$HOME/Downloads/models:/home/oppa-ai/Downloads/models"); fi
  # Refuse to proceed when a stale backup is present: rename would fail
  # after the stop below, and the rollback would then delete the working
  # original while restoring the stale backup.
  if "${DOCKER[@]}" inspect "$RUSTING_NAME-old" >/dev/null 2>&1; then
    warn "backup container '$RUSTING_NAME-old' already exists — a previous upgrade may have been interrupted. Inspect it ('${DOCKER[*]} logs $RUSTING_NAME-old'), remove it ('${DOCKER[*]} rm $RUSTING_NAME-old'), and rerun."
    return 1
  fi
  "${DOCKER[@]}" stop "$RUSTING_NAME" >/dev/null || return 1
  "${DOCKER[@]}" rename "$RUSTING_NAME" "$RUSTING_NAME-old" || return 1
  "${DOCKER[@]}" run -d --name "$RUSTING_NAME" --gpus "\"device=$AIVA_STRATA_GPU_DEVICE\"" --restart no \
    -p "127.0.0.1:$RUSTING_PORT:$RUSTING_PORT" \
    "${strata_mounts[@]}" \
    -e XDG_CACHE_HOME=/cache \
    "$RUSTING_IMAGE" "${old_cmd[@]}" >/dev/null

  if wait_container_healthy "$RUSTING_NAME" "http://127.0.0.1:$RUSTING_PORT/health" "$HEALTH_TIMEOUT"; then
    log "RustingStrata is healthy, removing old container and image"
    "${DOCKER[@]}" rm "$RUSTING_NAME-old" >/dev/null
    cleanup_docker "$current"
  else
    # Only roll back when the rename actually happened; otherwise the
    # original is untouched (still stopped) and there is nothing to restore.
    if "${DOCKER[@]}" inspect "$RUSTING_NAME-old" >/dev/null 2>&1; then
      rollback_container "$RUSTING_NAME"
    else
      warn "no backup container to restore (rename never completed); original untouched"
    fi
    if ! $was_running; then "${DOCKER[@]}" stop "$RUSTING_NAME" >/dev/null || true; fi
    return 1
  fi
  if ! $was_running; then
    log "strata was stopped before the upgrade; leaving it stopped (GPUs free)"
    "${DOCKER[@]}" stop "$RUSTING_NAME" >/dev/null
  fi
}

svc_mossinfer() {
  log "Upgrading MossInfer (native tarball; no official Docker image)"
  command -v curl >/dev/null || { warn "curl not found"; return 1; }
  command -v tar >/dev/null || { warn "tar not found"; return 1; }
  mkdir -p "$MOSSINFER_DIR" || return 1

  # Latest release asset: linux cu13 x86_64. Prefer the small
  # system-cuda package when CUDA 13 runtime libs are present (the full
  # package bundles ~360MB of CUDA libs); fall back to the full package.
  local variant="linux-cu13-x86_64"
  if ldconfig -p 2>/dev/null | grep -q 'libcudart\.so\.13' &&
     ldconfig -p 2>/dev/null | grep -q 'libcublasLt\.so\.13'; then
    variant="linux-cu13-x86_64-system-cuda"
  fi
  local api="https://api.github.com/repos/$MOSSINFER_REPO/releases/latest"
  local urls asset_url sums_url asset
  urls=$(curl -fsSL "$api" | grep -o '"browser_download_url": *"[^"]*"' | cut -d'"' -f4) || return 1
  asset_url=$(printf '%s\n' "$urls" | grep -E "mossinfer-[0-9.]+-$variant\.tar\.gz$" | head -n 1)
  sums_url=$(printf '%s\n' "$urls" | grep -E '/SHA256SUMS$' | head -n 1)
  [ -n "$asset_url" ] || { warn "no $variant tarball in latest MossInfer release"; return 1; }
  asset="$(basename "$asset_url")"
  local dest_dir="${asset%.tar.gz}"
  if [ -x "$MOSSINFER_DIR/$dest_dir/bin/moss-server" ] &&
     [ -f "$MOSSINFER_DIR/$dest_dir/.aiva-installed" ]; then
    log "already on $dest_dir"
    ln -sfnT "$dest_dir" "$MOSSINFER_DIR/current" || return 1
  else
    local tmp
    tmp=$(mktemp -d) || return 1
    log "Downloading $asset"
    if ! curl -fL --progress-bar -o "$tmp/$asset" "$asset_url"; then
      rm -rf "$tmp"; return 1
    fi
    [ -n "$sums_url" ] || { warn "no SHA256SUMS in latest MossInfer release; refusing unverified install"; rm -rf "$tmp"; return 1; }
    curl -fsSL -o "$tmp/SHA256SUMS" "$sums_url" || { warn "SHA256SUMS download failed; refusing unverified install"; rm -rf "$tmp"; return 1; }
    (cd "$tmp" && grep " $asset\$" SHA256SUMS | sha256sum -c -) || { warn "checksum mismatch for $asset"; rm -rf "$tmp"; return 1; }
    # Extract to staging; publish only after extraction + probe succeed,
    # so a partial install is never reused or selected.
    mkdir -p "$tmp/stage" || { rm -rf "$tmp"; return 1; }
    tar --no-same-owner -xzf "$tmp/$asset" -C "$tmp/stage" || { rm -rf "$tmp"; return 1; }
    if [ ! -x "$tmp/stage/$dest_dir/bin/moss-server" ]; then
      warn "moss-server missing after extraction: $dest_dir/bin/moss-server"
      rm -rf "$tmp"; return 1
    fi
    if ! "$tmp/stage/$dest_dir/bin/moss-server" --help >/dev/null 2>&1 &&
       ! "$tmp/stage/$dest_dir/bin/moss-server" --version >/dev/null 2>&1; then
      warn "moss-server probe failed (--help/--version); keeping current version"
      rm -rf "$tmp"; return 1
    fi
    touch "$tmp/stage/$dest_dir/.aiva-installed" || { rm -rf "$tmp"; return 1; }
    rm -rf "$MOSSINFER_DIR/$dest_dir"
    mv "$tmp/stage/$dest_dir" "$MOSSINFER_DIR/$dest_dir" || { rm -rf "$tmp"; return 1; }
    rm -rf "$tmp"
    ln -sfnT "$dest_dir" "$MOSSINFER_DIR/current" || return 1
    log "Installed $dest_dir -> $MOSSINFER_DIR/current"
  fi
  # Disk space: delete every previous version, keep only the live one.
  local d
  for d in "$MOSSINFER_DIR"/mossinfer-*; do
    [ -d "$d" ] || continue
    if [ "$(basename "$d")" != "$dest_dir" ]; then
      log "Removing old MossInfer $(basename "$d")"
      rm -rf "$d"
    fi
  done
}

main() {
  local target="${1:-all}" failed=()

  case "$target" in
    all)
      for s in searxng llama rustingstrata mossinfer; do "svc_$s" || failed+=("$s"); done ;;
    searxng|llama|rustingstrata|mossinfer)
      "svc_$target" || failed+=("$target") ;;
    *) die "Usage: $0 [all|searxng|llama|rustingstrata|mossinfer]" ;;
  esac

  if [ "${#failed[@]}" -ne 0 ]; then
    warn "Failed: ${failed[*]}"
    return 1
  fi
  log "Done."
}

main "$@"
