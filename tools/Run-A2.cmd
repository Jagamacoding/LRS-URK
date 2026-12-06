@echo off
REM Copyright (c) 2026 STU FEI URK
REM SPDX-License-Identifier: MIT
setlocal
set "WSL_UTF8=1"
echo Spustam Gazebo a automaticku misiu zadania 2 so vsetkymi poruchami.
echo Vzlet zacne po inicializacii. Po pristati sa simulacia automaticky ukonci.
wsl.exe -d LRS -u lrs --exec bash -lc "set -e; cd /home/lrs/lrs_ws; source tools/environment.sh; export GALLIUM_DRIVER=d3d12; exec python3 tools/localization_experiment.py --seed 42 --mission --faults --gui"
set "lrsResult=%errorlevel%"
if %lrsResult% EQU 0 (echo Misia bola dokoncena.) else (echo Test skoncil chybou. Podrobnosti su v priecinku vypisanom pri starte.)
pause
exit /b %lrsResult%
