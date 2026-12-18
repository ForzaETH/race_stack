#! /bin/bash
# Roboracer sim: https://roboracer.ai/sim/. Upstream is under development, so this will
# need to be updated
set -e

SCRIPT_DIR=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
SIM_DIR="$SCRIPT_DIR/../base_system/f110_simulator/roboracer_sim"

# UV for a contained python environnment
command -v uv > /dev/null || curl -LsSf https://astral.sh/uv/install.sh | sudo env UV_INSTALL_DIR=/usr/local/bin UV_NO_MODIFY_PATH=1 sh

# --locked to avoid modifying the submodule as we would like to keeep up with upstream
uv sync --locked --directory "$SIM_DIR"