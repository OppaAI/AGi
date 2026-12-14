#!/usr/bin/env bash
# Bootstrap local component checkouts, the Python environment, ROS packages, and the LLM backends.
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ENV_FILE="${AIVA_ENV_FILE:-$SCRIPT_DIR/.env}"

if [[ ! -f "$ENV_FILE" ]]; then
  cp "$SCRIPT_DIR/.env.example" "$ENV_FILE"
  chmod 600 "$ENV_FILE"
  printf 'Created %s; review its local settings, then run setup again.\n' "$ENV_FILE"
  exit 0
fi
set -a
# shellcheck disable=SC1090
source "$ENV_FILE"
set +a

fail() { printf '✗ %s\n' "$*" >&2; exit 1; }

SPEC_FILE="${AIVA_SPEC_FILE:-$SCRIPT_DIR/spec.yaml}"
CONFIG_PYTHON="${AIVA_PYTHON:-python3}"
command -v "$CONFIG_PYTHON" >/dev/null 2>&1 || fail "Python executable not found: $CONFIG_PYTHON"
"$CONFIG_PYTHON" -c 'import yaml' >/dev/null 2>&1 \
  || fail "PyYAML is required by wakeup.py. Install it in the bootstrap Python environment."
spec_path() {
  "$CONFIG_PYTHON" "$SCRIPT_DIR/wakeup.py" --spec "$SPEC_FILE" resolve "$1"
}
AGI_ROOT_DIR="${AGI_ROOT_DIR:-$(spec_path agi_root)}"
export AGI_ROOT_DIR
ROS_SETUP="${ROS_SETUP:-$(spec_path ros_setup)}"
AGI_BRANCH="${AGI_BRANCH:-dev}"
SHELL_DIR="${AIVA_SHELL_DIR:-$(spec_path shell_workspace)}"
CYPHER_DIR="${AIVA_CYPHER_DIR:-$(spec_path cypher_connect)}"
TELEPATHY_DIR="${AIVA_TELEPATHY_DIR:-$(spec_path telepathy_connect)}"
CONSOLE_DIR="${AIVA_CONSOLE_DIR:-$(spec_path console_connect)}"
INTERACTIVE_DIR="${AIVA_INTERACTIVE_DIR:-$(spec_path interactive_connect)}"
HEALTH_DIR="${AIVA_HEALTH_DIR:-$(spec_path health_connect)}"
MEMORY_DIR="${AIVA_MEMORY_REPO_DIR:-$(spec_path memory_connect)}"
CANVAS_DIR="${AGI_CANVAS_SOURCE_DIR:-$(spec_path canvas_source)}"
IMAGING_DIR="${AGI_IMAGING_SOURCE_DIR:-$(spec_path imaging_source)}"

clone_or_check() {
  local url="$1" destination="$2" branch="${3:-$AGI_BRANCH}"
  if [[ -d "$destination/.git" || -f "$destination/.git" ]]; then
    return
  fi
  [[ ! -e "$destination" ]] || fail "$destination exists but is not a Git checkout; move it aside and retry."
  mkdir -p "$(dirname -- "$destination")"
  git clone --branch "$branch" "$url" "$destination"
}

link_component() {
  local link="$1" target="$2" relative_target
  [[ -d "$target" ]] || fail "Component checkout is missing at $target"
  relative_target="$(realpath --relative-to="$(dirname -- "$link")" "$target")"
  mkdir -p "$(dirname -- "$link")"
  if [[ -L "$link" ]]; then
    [[ "$(readlink -f "$link")" == "$(readlink -f "$target")" ]] \
      || fail "$link points somewhere else; inspect and fix it before setup."
  elif [[ -e "$link" ]]; then
    fail "$link exists and is not the expected symlink; inspect it before setup."
  else
    ln -s "$relative_target" "$link"
  fi
}

clone_or_check https://github.com/Project-AGi/shell.git "$SHELL_DIR"
clone_or_check https://github.com/Project-AGi/cypher.git "$CYPHER_DIR"
clone_or_check https://github.com/Project-AGi/telepathy.git "$TELEPATHY_DIR"
clone_or_check https://github.com/Project-AGi/console.git "$CONSOLE_DIR"
clone_or_check https://github.com/Project-AGi/interactive.git "$INTERACTIVE_DIR"
clone_or_check https://github.com/Project-AGi/health.git "$HEALTH_DIR"
clone_or_check https://github.com/Project-AGi/memory.git "$MEMORY_DIR"
clone_or_check https://github.com/Project-AGi/canvas.git "$CANVAS_DIR"
clone_or_check https://github.com/Project-AGi/imaging.git "$IMAGING_DIR"

link_component "$SHELL_DIR/src/cryptic_signal_core" "$CYPHER_DIR"
link_component "$SHELL_DIR/src/telepathy_receptor" "$TELEPATHY_DIR"
link_component "$SHELL_DIR/src/telepathic_management" "$CONSOLE_DIR"
link_component "$SHELL_DIR/src/agi_logging" "$HEALTH_DIR"
for package_xml in \
  "$SHELL_DIR/src/cryptic_signal_core/package.xml" \
  "$SHELL_DIR/src/telepathy_receptor/package.xml" \
  "$SHELL_DIR/src/telepathic_management/package.xml" \
  "$SHELL_DIR/src/agi_logging/package.xml"; do
  [[ -f "$package_xml" ]] || fail "Component package is missing at $package_xml. Update the sibling repository to its populated dev branch."
done

[[ -f "$ROS_SETUP" ]] || fail "ROS setup not found: $ROS_SETUP. Install/source ROS 2 Jazzy first."
set +u
source "$ROS_SETUP"
set -u
command -v colcon >/dev/null 2>&1 || fail "colcon is missing. Install ROS 2 colcon extensions first."
command -v rosdep >/dev/null 2>&1 || fail "rosdep is missing. Install and initialize rosdep, then rerun setup."

VENV_DIR="${AIVA_VENV:-$(spec_path python_venv)}"
case "$VENV_DIR" in
  /*) ;;
  *) VENV_DIR="$SCRIPT_DIR/$VENV_DIR" ;;
esac
if [[ ! -x "$VENV_DIR/bin/python" ]]; then
  "$CONFIG_PYTHON" -m venv --system-site-packages "$VENV_DIR"
fi
"$VENV_DIR/bin/python" -m pip install --upgrade pip
TEMP_REQUIREMENTS="$(mktemp "$SCRIPT_DIR/.requirements.XXXXXX")"
trap 'rm -f "$TEMP_REQUIREMENTS"' EXIT
sed \
  -e '\|^-e \.\./capability/canvas$|d' \
  -e '\|^-e \.\./capability/imaging$|d' \
  -e '\|^-e \./mind/memory$|d' \
  -e '\|^-e \./interactive$|d' \
  "$SCRIPT_DIR/requirements.txt" > "$TEMP_REQUIREMENTS"
(cd "$SCRIPT_DIR" && "$VENV_DIR/bin/python" -m pip install -r "$TEMP_REQUIREMENTS")
"$VENV_DIR/bin/python" -m pip install \
  -e "$CANVAS_DIR" \
  -e "$IMAGING_DIR" \
  -e "$MEMORY_DIR" \
  -e "$INTERACTIVE_DIR"

(cd "$SHELL_DIR" && rosdep install --from-paths src --ignore-src -r -y)
(cd "$SHELL_DIR" && colcon build --cmake-args "-DPython3_EXECUTABLE=$VENV_DIR/bin/python")

# ---- LLM backends: first install (llama.cpp + RustingStrata, in Docker) ----
# AIVA links to LLMs through these two backends, both in containers on the
# PC. setup.sh used to leave them out: spec.yaml points at them
# (llama_cpp_connect, rustingstrata_config) and models/ holds their
# configs, but the checkouts and builds were manual — a fresh install had
# no LLM backend at all. Now it pulls the official llama.cpp server image
# (no build) and builds the RustingStrata image from its repo Dockerfile,
# then starts the llama.cpp router container (the aiva-brain backend on
# :9931; launch.sh reuses the busy port and never starts the native
# binary). The container uses --restart no: the GPUs stay free between
# AIVA sessions; launch.sh starts the stopped container and stops it
# again on exit. RustingStrata's image is built but its container is NOT started
# here — it is the optional second backend (launch.sh only starts it with
# AIVA_STRATA_ENABLED=1); the run command is printed below. Set
# AIVA_SKIP_LLM=1 to skip this leg (e.g. a machine with no NVIDIA GPU).
if [[ "${AIVA_SKIP_LLM:-0}" != "1" ]]; then
  # install.sh installs Docker + the NVIDIA Container Toolkit; setup.sh
  # can also run on its own, so fail clearly when Docker is unusable.
  # Docker group membership only applies on the next login, so fall back
  # to sudo for this run when plain docker is not yet usable.
  if docker info >/dev/null 2>&1; then
    DOCKER=(docker)
  elif sudo docker info >/dev/null 2>&1; then
    DOCKER=(sudo docker)
  else
    fail "Docker is missing or not running. Install Docker and the NVIDIA Container Toolkit first (AIVA/install.sh does this), then rerun setup."
  fi
  LLAMA_IMAGE="ghcr.io/ggml-org/llama.cpp:server-cuda"
  RUSTING_DIR="$HOME/RustingStrata"
  # GPU pinning (2x RTX 3060 machine): aiva-brain and RustingStrata must NOT
  # share a GPU. Both default to CUDA device 0, so with --gpus all Strata
  # (~11 GB) starves the router (CUDA OOM on Ministral load) and the desktop
  # on GPU 0 -- the 2026-12-13 launch froze the machine exactly this way.
  # Brain keeps GPU 0 (the display GPU, as it always ran), Strata gets the
  # compute-only GPU 1. Override with AIVA_BRAIN_GPU_DEVICE /
  # AIVA_STRATA_GPU_DEVICE on other layouts.
  AIVA_BRAIN_GPU_DEVICE="${AIVA_BRAIN_GPU_DEVICE:-0}"
  AIVA_STRATA_GPU_DEVICE="${AIVA_STRATA_GPU_DEVICE:-1}"
  # The router preset (models/llama.cpp/llama-router.ini) lists model
  # paths as absolute host paths (/home/oppa-ai/AGi/models/...), so the
  # models directory is mounted to that exact path inside the container.
  MODELS_HOST_DIR="$AGI_ROOT_DIR/models"
  MODELS_CONTAINER_DIR="/home/oppa-ai/AGi/models"
  # llama.cpp: pull the official CUDA server image (no build, no checkout),
  # then verify GPU passthrough works before starting anything. A failure
  # here means the NVIDIA driver or Container Toolkit is not set up.
  "${DOCKER[@]}" pull "$LLAMA_IMAGE"
  "${DOCKER[@]}" run --rm --gpus all "$LLAMA_IMAGE" --list-devices >/dev/null 2>&1 \
    || fail "Docker cannot see the GPU (--gpus all failed). Check the NVIDIA driver and the NVIDIA Container Toolkit, then rerun setup."
  # RustingStrata: the repo has no published image, so build it from its
  # Dockerfile (cargo build runs inside the image; layer-cached on reruns).
  clone_or_check https://github.com/RustingStudio/RustingStrata.git "$RUSTING_DIR" main
  "${DOCKER[@]}" build -t rustingstrata "$RUSTING_DIR"
  # Start the llama.cpp router (aiva-brain) on :9931 to verify it, then
  # stop it again (launch.sh starts it per session). Flags mirror
  # launch.sh's direct spawn (--models-preset, --models-max,
  # --models-memory-margin); the image already binds 0.0.0.0 inside the
  # container (LLAMA_ARG_HOST), and -p binds it to loopback on the host.
  # Reruns reuse the existing container (docker start) instead of
  # creating a duplicate; recreate it by hand if its args must change.
  # The checkout's models/ entries are symlinks to the real weight dirs;
  # mount those too or the links dangle inside the container. Skip a
  # mount whose host dir is absent instead of letting Docker create an
  # empty one. Weights are read-only; the router writes nothing to them.
  BRAIN_MOUNTS=(-v "$MODELS_HOST_DIR:$MODELS_CONTAINER_DIR")
  if [ -d /opt/agi/models ]; then BRAIN_MOUNTS+=(-v /opt/agi/models:/opt/agi/models:ro); fi
  if [ -d "$HOME/Downloads" ]; then BRAIN_MOUNTS+=(-v "$HOME/Downloads:$HOME/Downloads:ro"); fi
  # Remember whether this run started the router: setup only proves the
  # container starts, it does not own the session lifecycle, so a router
  # this leg started is stopped again below for launch.sh to own.
  setup_started_brain=false
  if "${DOCKER[@]}" ps -a --format '{{.Names}}' | grep -qx aiva-brain; then
    if ! "${DOCKER[@]}" inspect -f '{{.State.Running}}' aiva-brain 2>/dev/null | grep -q true; then
      "${DOCKER[@]}" start aiva-brain >/dev/null
      setup_started_brain=true
    fi
  else
    "${DOCKER[@]}" run -d --name aiva-brain --gpus "\"device=$AIVA_BRAIN_GPU_DEVICE\"" --restart no \
      -p 127.0.0.1:${AIVA_LLM_PORT:-9931}:8080 \
      "${BRAIN_MOUNTS[@]}" \
      "$LLAMA_IMAGE" \
      --models-preset "$MODELS_CONTAINER_DIR/llama.cpp/llama-router.ini" \
      --models-max 3 --models-memory-margin 512 \
      --reasoning-effort medium --port 8080
    setup_started_brain=true
  fi
  # A container that exits at once (bad flags, missing preset) is a setup
  # failure, not a slow model load — catch it now, not at launch time.
  [[ "$("${DOCKER[@]}" inspect -f '{{.State.Running}}' aiva-brain)" == "true" ]] \
    || fail "aiva-brain container exited right after starting; inspect it with: ${DOCKER[*]} logs aiva-brain"
  if $setup_started_brain; then
    printf '%s\n' "aiva-brain verified; stopping it (launch.sh starts it per session)"
    "${DOCKER[@]}" stop aiva-brain >/dev/null
  fi
  # RustingStrata: image built, container not started (optional backend).
  # Presets list model paths via the checkout's models/ symlinks
  # (/home/oppa-ai/AGi/models/<dir>/...), so that tree is mounted at its
  # host path; the preset's own addr is overridden to 0.0.0.0:8080
  # (a container's 127.0.0.1 is unreachable from the host). /cache holds
  # the calibration and compiled kernels — without the mount every new
  # container starts uncalibrated. The repo presets live in
  # models/rustingstrata/, so that dir is mounted where the --preset path
  # points; /opt/agi/models and ~/Downloads/models carry the real weights
  # behind the checkout's models/ symlinks.
  STRATA_CACHE_DIR="${XDG_CACHE_HOME:-$HOME/.cache}/rustingstrata"
  mkdir -p "$STRATA_CACHE_DIR"
  printf 'RustingStrata image built (not started — it is the optional second backend).\n'
  # Host port must match AIVA_STRATA_PORT in AIVA/.env (launch.sh health-
  # checks that port and now fails fast when the container disagrees).
  printf 'Start it with: %s run -d --name strata --gpus %s --restart no -p 127.0.0.1:%s:8080 -v %s/rustingstrata:/opt/agi/models/rustingstrata -v %s:/home/oppa-ai/AGi/models -v /opt/agi/models:/opt/agi/models -v %s/Downloads/models:/home/oppa-ai/Downloads/models -v %s:/cache -e XDG_CACHE_HOME=/cache rustingstrata serve --preset /opt/agi/models/rustingstrata/inkling-2-mini.toml --addr 0.0.0.0:8080\n' \
    "${DOCKER[*]}" "'\"device=$AIVA_STRATA_GPU_DEVICE\"'" "${AIVA_STRATA_PORT:-8080}" "$MODELS_HOST_DIR" "$MODELS_HOST_DIR" "$HOME" "$STRATA_CACHE_DIR"
else
  printf 'Skipping LLM backends (AIVA_SKIP_LLM=1); AIVA will have no local LLM until the llama.cpp and RustingStrata containers are up.\n'
fi

# MossInfer painting sidecar (native tarball, no Docker image): install
# or upgrade via upgrade.sh, which deletes previous versions. Weights
# are separate (~/AGi/models/mossimage); skip with AIVA_SKIP_MOSS=1.
if [[ "${AIVA_SKIP_MOSS:-0}" != "1" ]]; then
  "$SCRIPT_DIR/upgrade.sh" mossinfer || printf 'MossInfer install failed; painting unavailable until AIVA/upgrade.sh mossinfer succeeds.\n'
fi

printf '\nAIVA setup completed. Start with: %q\n' "$SCRIPT_DIR/launch.sh"
printf 'Component branch: %s (existing checkouts were left unchanged).\n' "$AGI_BRANCH"
