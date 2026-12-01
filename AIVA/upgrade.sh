#!/usr/bin/env bash
# upgrade.sh (AIVA) - SearXNG (Docker) + llama.cpp and RustingStrata (native builds)
# Usage: ./upgrade.sh [all|searxng|llama|rustingstrata]   (default: all)

set -euo pipefail

# ---------- CONFIG (edit me) ----------
# SearXNG (Docker)
SEARXNG_NAME="searxng"
SEARXNG_IMAGE="searxng/searxng:latest"
SEARXNG_PORT="8888:8080"

# llama.cpp (native)
LLAMA_DIR="$HOME/llama.cpp"
CUDA_ARCH="86"                 				# RTX 3060 = sm_86
BUILD_JOBS="4"                 				# lower to 4 if the build gets "Killed" "$(nproc)"
LLAMA_SERVICE=""                      # leave empty: don't auto-restart aiva-brain after rebuild; restart it yourself

# RustingStrata (native)
RUSTING_DIR="$HOME/RustingStrata"
RUSTING_BUILD_CMD=""           				# "" = auto-detect (Cargo / CMake / Make); or set e.g. "cargo build --release"
RUSTING_SERVICE=""                    # or "user:<name>" if RustingStrata has its own service
# --------------------------------------

log()  { echo -e "\n\033[1;36m==> $*\033[0m"; }
warn() { echo -e "\033[1;33m[warn]\033[0m $*"; }
die()  { echo -e "\033[1;31m[error]\033[0m $*" >&2; exit 1; }

restart_service() {
  local svc="$1" scope=""
  if [ -z "$svc" ]; then
    warn "no service configured, restart it yourself to use the new build"
    return 0
  fi

  # "user:NAME" = systemd user service, plain "NAME" = system service
  if [[ "$svc" == user:* ]]; then
    svc="${svc#user:}"
    log "Restarting $svc (user service)"
    systemctl --user restart "$svc" || return 1
    sleep 2
    systemctl --user is-active --quiet "$svc" && log "$svc is active" \
      || { warn "$svc failed, check: journalctl --user -u $svc -n 50"; return 1; }
  else
    log "Restarting $svc"
    sudo systemctl restart "$svc" || return 1
    sleep 2
    systemctl is-active --quiet "$svc" && log "$svc is active" \
      || { warn "$svc failed, check: journalctl -u $svc -n 50"; return 1; }
  fi
}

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

svc_searxng() {
  log "Upgrading SearXNG (Docker)"
  docker inspect "$SEARXNG_NAME" >/dev/null 2>&1 || { warn "container '$SEARXNG_NAME' not found"; return 1; }
  docker pull "$SEARXNG_IMAGE" || return 1

  local current latest
  current=$(docker inspect -f '{{.Image}}' "$SEARXNG_NAME")
  latest=$(docker image inspect -f '{{.Id}}' "$SEARXNG_IMAGE")
  if [ "$current" = "$latest" ]; then log "already on the latest image"; return 0; fi

  # reattach the existing volumes (keeps settings.yml)
  local mount_args=() m
  while IFS= read -r m; do
    [ -n "$m" ] && mount_args+=(-v "$m")
  done < <(docker inspect -f \
    '{{range .Mounts}}{{if eq .Type "volume"}}{{.Name}}{{else}}{{.Source}}{{end}}:{{.Destination}}{{if not .RW}}:ro{{end}}{{println}}{{end}}' "$SEARXNG_NAME")
  [ "${#mount_args[@]}" -gt 0 ] || { warn "no mounts found, refusing to recreate it empty"; return 1; }

  docker stop "$SEARXNG_NAME" >/dev/null
  docker rename "$SEARXNG_NAME" "$SEARXNG_NAME-old"
  docker run -d --name "$SEARXNG_NAME" --restart unless-stopped \
    -p "$SEARXNG_PORT" "${mount_args[@]}" "$SEARXNG_IMAGE" >/dev/null

  local ok=false
  for _ in $(seq 1 20); do
    if curl -fsS -o /dev/null "http://localhost:${SEARXNG_PORT%%:*}/healthz"; then ok=true; break; fi
    sleep 1
  done

  if $ok; then
    log "SearXNG is healthy, removing old container"
    docker rm "$SEARXNG_NAME-old" >/dev/null
  else
    warn "SearXNG not healthy, rolling back"
    docker logs --tail 30 "$SEARXNG_NAME" || true
    docker rm -f "$SEARXNG_NAME" >/dev/null
    docker rename "$SEARXNG_NAME-old" "$SEARXNG_NAME"
    docker start "$SEARXNG_NAME" >/dev/null
    return 1
  fi
}

svc_llama() {
  log "Upgrading llama.cpp"
  git_update "$LLAMA_DIR" || return 1
  cd "$LLAMA_DIR"

  # always run the (incremental) build, so an interrupted build is resumed
  log "Building (incremental)"
  cmake -B build \
    -DGGML_CUDA=ON \
    -DCMAKE_CUDA_ARCHITECTURES="$CUDA_ARCH" \
    -DCMAKE_BUILD_TYPE=Release || return 1
  cmake --build build --config Release -j "$BUILD_JOBS" \
    --target llama-server llama-cli || return 1

  ./build/bin/llama-server --version 2>&1 | head -n 1 || true
  restart_service "$LLAMA_SERVICE"
}

svc_rustingstrata() {
  log "Upgrading RustingStrata"
  git_update "$RUSTING_DIR" || return 1
  cd "$RUSTING_DIR"

  local cmd="$RUSTING_BUILD_CMD"
  if [ -z "$cmd" ]; then
    if   [ -f Cargo.toml ];     then cmd="cargo build --release"
    elif [ -f CMakeLists.txt ]; then cmd="cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j $BUILD_JOBS"
    elif [ -f Makefile ];       then cmd="make -j $BUILD_JOBS"
    else warn "can't detect the build system, set RUSTING_BUILD_CMD"; return 1
    fi
  fi

  log "Building: $cmd"
  bash -c "$cmd" || return 1
  restart_service "$RUSTING_SERVICE"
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
