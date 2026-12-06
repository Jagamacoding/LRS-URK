# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
param(
    [int]$Seed = 42,
    [switch]$Headless,
    [switch]$NoFaults,
    [string]$Distro = 'LRS',
    [string]$Workspace = '/home/lrs/lrs_ws'
)

# Windows convenience launcher for this PC; portable Linux instructions are in docs.
$env:WSL_UTF8 = '1'
$launchScript = 'set -e; cd "$1"; source tools/environment.sh; export GALLIUM_DRIVER="${GALLIUM_DRIVER:-d3d12}"; shift; exec python3 tools/localization_experiment.py "$@"'
$launchArguments = @('-d', $Distro, '-u', 'lrs', '--exec', 'bash', '-lc', $launchScript, '--', $Workspace, '--seed', "$Seed", '--mission')
if (-not $Headless) { $launchArguments += '--gui' }
if (-not $NoFaults) { $launchArguments += '--faults' }
& wsl @launchArguments
exit $LASTEXITCODE
