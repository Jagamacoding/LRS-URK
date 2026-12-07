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
$launchScript = 'set -e; cd "$1"; source tools/environment.sh; export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe LP_NUM_THREADS=4; shift; exec python3 tools/localization_experiment.py "$@"'
$launchArguments = @('-d', $Distro, '-u', 'lrs', '--exec', 'bash', '-lc', $launchScript, '--', $Workspace, '--seed', "$Seed", '--mission')
if (-not $Headless) { $launchArguments += '--gui' }
if (-not $Headless -and -not $SoftwareRendering) { $launchArguments += @('--gpu-gui', '--gui-engine', 'ogre') }
if (-not $NoFaults) { $launchArguments += '--faults' }
if ($Headless) { Write-Host 'Zobrazenie: bez grafickeho okna.' }
elseif ($SoftwareRendering) { Write-Host 'Zobrazenie: CPU, odlahcene softverove vykreslovanie.' }
else { Write-Host 'Zobrazenie: GPU, kompatibilny rezim Ogre 1; senzorovy server CPU.' }
& wsl @launchArguments
exit $LASTEXITCODE
