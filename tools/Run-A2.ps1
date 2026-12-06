# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
param(
    [int]$Seed = 42,
    [switch]$Headless,
    [switch]$NoFaults,
    [switch]$SoftwareRendering,
    [string]$Distro = 'LRS',
    [string]$Workspace = '/home/lrs/lrs_ws'
)

# Windows convenience launcher for this PC; portable Linux instructions are in docs.
$env:WSL_UTF8 = '1'
$launchScript = 'set -e; cd "$1"; source tools/environment.sh; if [[ "$2" == "software" ]]; then export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe LP_NUM_THREADS=2; else export GALLIUM_DRIVER="${GALLIUM_DRIVER:-d3d12}"; fi; shift 2; exec python3 tools/localization_experiment.py "$@"'
$renderMode = if ($SoftwareRendering) { 'software' } else { 'default' }
$launchArguments = @('-d', $Distro, '-u', 'lrs', '--exec', 'bash', '-lc', $launchScript, '--', $Workspace, $renderMode, '--seed', "$Seed", '--mission')
if (-not $Headless) { $launchArguments += '--gui' }
if (-not $NoFaults) { $launchArguments += '--faults' }
& wsl @launchArguments
exit $LASTEXITCODE
