#!/bin/sh
# AGi one-line installer — OppaAI/AGi, lives at AIVA/install.sh
#
# Usage (pretend-main: the nested layout is designed as if main is done;
# until the merge, use the dev URL):
#   curl -LsSf https://raw.githubusercontent.com/OppaAI/AGi/main/AIVA/install.sh | sh
#   curl -LsSf https://raw.githubusercontent.com/OppaAI/AGi/dev/AIVA/install.sh | AGI_BRANCH=dev sh
#
# With his own subdomain (GitHub Pages serves the file directly):
#   curl -LsSf https://oppa-ai.is-not-a.dev/AIVA/install.sh | AGI_BRANCH=dev sh
#   (Pages source is dev for now — drop the AGI_BRANCH=dev override after the
#    dev → main merge; the same URL then serves the main-branch script.)
#
# What it does — front door only:
#   1. Checks Ubuntu 24.04 + sudo; installs ROS 2 Jazzy via apt if
#      /opt/ros/jazzy is missing, and ros-dev-tools (colcon, rosdep) when
#      they are missing — even if ROS is already installed.
#      Docker + the NVIDIA Container Toolkit are installed the same way
#      when missing, so the LLM backends can run in containers with GPU access.
#   2. Clones OppaAI/AGi ($AGI_BRANCH, default main) to ~/AGi (skip if there).
#   3. Initializes rosdep sources (when absent) and updates its cache, then
#      runs: bash ~/AGi/AIVA/setup.sh
#      setup.sh + spec.yaml do the heavy lifting: cloning/linking every
#      component checkout into its mapped path, venv, rosdep, colcon.
#      setup.sh also pulls/builds the LLM backend images (llama.cpp,
#      RustingStrata) and starts their containers.
#      This script deliberately does NOT clone the org repos itself and
#      does NOT build AuRoRA — setup.sh owns that.
#   4. Prints the next steps and stops — it does NOT launch Ollama, vLLM,
#      or Grace.
#
# First-run note: setup.sh creates .env and exits so settings can be
# reviewed before it does anything. This installer surfaces that: if
# setup.sh stops at .env creation, review the .env it created, then
# re-run this installer to continue.
#
# Rules (uv-style): POSIX sh only (no bashisms — this is piped to `sh`),
# idempotent (safe to run twice; existing checkouts are skipped, never
# re-cloned or wiped), and every failure says what is missing.
set -eu

AGI_DIR="${AGI_DIR:-$HOME/AGi}"
BRANCH="${AGI_BRANCH:-main}"

say() { printf '%s\n' "$*"; }
die() { printf 'installer: %s\n' "$*" >&2; exit 1; }
have() { command -v "$1" >/dev/null 2>&1; }

# --- 0. Preconditions -------------------------------------------------------
[ "$(id -u)" != "0" ] || die "do not run as root — run as your normal user (sudo is used where needed)."
have sudo || die "sudo is required but not found."
have curl || die "curl is required but not found."
have git || {
    say "Installing git..."
    sudo apt-get update && sudo apt-get install -y git
}

# ROS 2 Jazzy targets Ubuntu 24.04; warn (don't die) elsewhere.
if [ -r /etc/os-release ]; then
    # shellcheck disable=SC1091
    . /etc/os-release
    case "${VERSION_ID:-}" in
        24.04) ;;
        *) say "Warning: this installer targets Ubuntu 24.04 (found ${PRETTY_NAME:-unknown}); ROS Jazzy setup may differ." ;;
    esac
fi

# --- 1. ROS 2 Jazzy ---------------------------------------------------------
if [ -d /opt/ros/jazzy ]; then
    say "ROS 2 Jazzy found at /opt/ros/jazzy — skipping ROS install."
else
    say "ROS 2 Jazzy not found — installing..."
    sudo apt-get update
    sudo apt-get install -y software-properties-common curl gnupg lsb-release
    sudo add-apt-repository -y universe
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main" \
        | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
    sudo apt-get update
    sudo apt-get install -y ros-jazzy-desktop
    say "ROS 2 Jazzy installed. Source it in new shells: source /opt/ros/jazzy/setup.bash"
fi

# setup.sh needs colcon and rosdep; ros-jazzy-desktop does not include them —
# they come from ros-dev-tools. Install when missing, even if ROS was already
# installed (safe to skip on reruns: both tools present means nothing to do).
if ! have colcon || ! have rosdep; then
    say "Installing ROS development tools (colcon, rosdep)..."
    sudo apt-get update
    sudo apt-get install -y ros-dev-tools
fi

# --- 1b. Docker + NVIDIA Container Toolkit ----------------------------------
# The LLM backends run in Docker (llama.cpp's official image, RustingStrata
# built from its repo Dockerfile) — setup.sh pulls/builds the images and
# starts the containers. Install Docker and the NVIDIA Container Toolkit
# when missing, so GPU passthrough (--gpus all) works.
if ! have docker; then
    say "Installing Docker..."
    sudo apt-get update
    sudo apt-get install -y docker.io
fi
# Let the normal user run docker without sudo in future sessions. Group
# membership only takes effect on the next login — setup.sh falls back to
# `sudo docker` for this run if plain docker is not yet usable.
if ! id -nG | grep -qw docker; then
    sudo usermod -aG docker "$USER" || say "Warning: could not add $USER to the docker group — docker commands may need sudo."
fi
if ! have nvidia-ctk; then
    say "Installing NVIDIA Container Toolkit (GPU access inside containers)..."
    # NVIDIA publishes an ASCII-armored key; APT expects binary OpenPGP
    # data in a .gpg file, so dearmor it before saving.
    curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey \
        | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
    curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
        | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#' \
        | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list >/dev/null
    sudo apt-get update
    sudo apt-get install -y nvidia-container-toolkit
fi
# Register the NVIDIA runtime with Docker as a separate step from the
# toolkit install: the toolkit may already exist (e.g. for containerd, or
# from a run that failed after installing it) while Docker is newly
# installed or was never configured, and the later --gpus all probe fails
# without it. Only restart Docker when the runtime was missing, so reruns
# do not interrupt running containers.
if sudo docker info --format '{{json .Runtimes}}' 2>/dev/null | grep -q nvidia; then
    say "NVIDIA runtime already registered with Docker — skipping."
else
    say "Registering the NVIDIA runtime with Docker..."
    sudo nvidia-ctk runtime configure --runtime=docker
    sudo systemctl restart docker || say "Warning: could not restart docker — restart it by hand and re-run this installer."
fi

# --- 2. Clone AGi -----------------------------------------------------------
if [ -d "$AGI_DIR/.git" ]; then
    say "Skipping AGi clone — already checked out at $AGI_DIR."
elif [ -e "$AGI_DIR" ]; then
    die "$AGI_DIR exists but is not a git checkout — move it aside and re-run."
else
    say "Cloning OppaAI/AGi ($BRANCH) -> $AGI_DIR ..."
    git clone --branch "$BRANCH" https://github.com/OppaAI/AGi.git "$AGI_DIR"
fi

# --- 3. Hand over to setup.sh ----------------------------------------------
# setup.sh (AIVA/) + spec.yaml own the rest: component checkouts in their
# mapped paths, venv, rosdep, colcon. No org-repo cloning here.
[ -f "$AGI_DIR/AIVA/setup.sh" ] || die "AIVA/setup.sh not found in $AGI_DIR — is this the AGi checkout (branch $BRANCH)?"

# setup.sh runs `rosdep install`, which needs initialized sources and an
# updated cache. Initialize only when absent (reruns keep their sources);
# update as the normal user (no sudo — the cache lives under ~/.ros).
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    say "Initializing rosdep sources..."
    sudo rosdep init
fi
say "Updating rosdep cache..."
rosdep update || say "Warning: rosdep update failed — setup may fail if the cache is empty."

# setup.sh creates .env and exits 0 on first run, before installing. Remember
# whether .env existed, so a fresh .env afterwards means "paused to review",
# not "done" — never print completion for a pause.
ENV_FILE="${AIVA_ENV_FILE:-$AGI_DIR/AIVA/.env}"
ENV_EXISTED=0
[ -f "$ENV_FILE" ] && ENV_EXISTED=1
say "Running AIVA/setup.sh — it does the install from here."
say "Note: on first run setup.sh creates .env and stops so you can review"
say "it. If it stops there, review the .env, then re-run this installer."
if bash "$AGI_DIR/AIVA/setup.sh"; then
    if [ "$ENV_EXISTED" -eq 0 ] && [ -f "$ENV_FILE" ]; then
        say "setup.sh created $ENV_FILE and stopped so you can review it."
        say "Review its local settings, then re-run this installer to continue."
        exit 1
    fi
    say "setup.sh finished."
else
    say "setup.sh stopped. If it just created .env, review it, then re-run"
    say "this installer to continue. If it failed for another reason, the"
    say "error above is the place to look."
    exit 1
fi

# --- 4. Next steps (no auto-launch) -----------------------------------------
# setup.sh builds the shell workspace (spec.yaml shell_workspace, resolved the
# same way setup.sh resolves it via wakeup.py). Point at that overlay, not
# $AGI_DIR — no colcon build runs at the repo root. Falls back to the
# default workspace if the resolver is unavailable.
SHELL_DIR="${AIVA_SHELL_DIR:-}"
if [ -z "$SHELL_DIR" ]; then
    SHELL_DIR=$("${AIVA_PYTHON:-python3}" "$AGI_DIR/AIVA/wakeup.py" --spec "$AGI_DIR/AIVA/spec.yaml" resolve shell_workspace 2>/dev/null) || SHELL_DIR="$AGI_DIR/AIVA/shell"
    [ -n "$SHELL_DIR" ] || SHELL_DIR="$AGI_DIR/AIVA/shell"
fi
say "AGi install done."
say "Next steps:"
say "  source /opt/ros/jazzy/setup.bash"
say "  source $SHELL_DIR/install/setup.bash   # the shell workspace overlay"
say "Then start inference (Ollama/vLLM) and Grace separately — see the README."
