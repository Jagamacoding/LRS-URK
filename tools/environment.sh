#!/usr/bin/env bash
# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
# Source in each terminal. All locations can be overridden before sourcing.
export LRS_URK_DIR="${LRS_URK_DIR:-$HOME/LRS-URK}"
export ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
export ARDUPILOT_GAZEBO_DIR="${ARDUPILOT_GAZEBO_DIR:-$HOME/ardupilot_gazebo}"
source "/opt/ros/${LRS_ROS_DISTRO:-${ROS_DISTRO:-jazzy}}/setup.bash"
lrs_workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f "$lrs_workspace/install/setup.bash" ]]; then
  source "$lrs_workspace/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-47}"
export GZ_PARTITION="${GZ_PARTITION:-lrs_assignment2}"
export GZ_VERSION=harmonic
export GZ_SIM_SYSTEM_PLUGIN_PATH="$ARDUPILOT_GAZEBO_DIR/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="$LRS_URK_DIR/models:$ARDUPILOT_GAZEBO_DIR/models:$ARDUPILOT_GAZEBO_DIR/worlds:${GZ_SIM_RESOURCE_PATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
unset lrs_workspace
