# Assignment 2 – drone localisation

Autoritatívne požiadavky: učiteľský `assignments/assignment2/localization.md`,
revízia `3ae12cf9086f1cf3eb7f419b107fe487b98fc847`.
Vývoj prebieha vo vetve `assignment2`; hotové A1 zostáva vo vetve `assignment1`.

## Spustenie na tomto PC

Distribúcia WSL `LRS` už obsahuje potrebné prostredie. Pracovné zdroje sú
v `/home/lrs/lrs_ws`, z Windows cez `\\wsl.localhost\LRS\home\lrs\lrs_ws`.
Netreba meniť dual boot ani inštalovať ďalší systém.
V pôvodnom Windows priečinku `LRS/setup/Spustit-A2.cmd` je pripravené
spustenie dvojklikom. Zapne viditeľné Gazebo a celý test so seedom 42.
Lokálna kópia je z verzovaného `tools/Run-A2.cmd` a používa workspace vo WSL.

```powershell
# PowerShell: celý let vrátane troch porúch, viditeľné Gazebo
# Lokálna kópia: Windows môže nepodpísaný skript priamo z WSL sieťovej cesty blokovať.
Copy-Item '\\wsl.localhost\LRS\home\lrs\lrs_ws\tools\Run-A2.ps1' "$env:TEMP\Run-LRS-A2.ps1"
& "$env:TEMP\Run-LRS-A2.ps1" -Seed 42
# Bez okna / bez fault experimentu:
# ... -Seed 73 -Headless
# ... -Seed 123 -NoFaults
```

Z Linux terminálu, z koreňa tohto repozitára:

```bash
source tools/environment.sh
# Na tomto Windows/AMD WSL počítači, ak nepoužívame PowerShell launcher:
export GALLIUM_DRIVER=d3d12
python3 tools/localization_experiment.py --seed 42 --mission --faults --gui
```

Po štarte netreba riadiť dron. Skript spustí vlastné procesy, nahrá bag,
vykoná 15 s GPS výpadok v druhej rovnej časti, outlier a 3 s VO výpadok,
počká na DONE/disarmed a procesy ukončí. Spúšťať iba jednu simuláciu naraz.
`Run: ...` vypíše priečinok výsledku. Analýza sa vykoná samostatne:

```bash
python3 tools/analyze_flight.py runs/mission-faults-s42-TIMESTAMP
```

## Závislosti a čistý Linux checkout

Overované prostredie: Ubuntu 24.04, ROS Jazzy, Gazebo Harmonic 8.15,
MAVROS 2.16, Python 3.12/NumPy 1.26; ROS knižnice nevyžadujú pip.
ArduPilot `1511f27194f1dcc3728270883047bdf022b3fd53`,
ardupilot_gazebo `cc0290d964dfa373531963a8fc39093a0836af0a`.
Na už pripravenom školskom Linuxe treba overiť dostupnosť týchto balíkov:

```bash
sudo apt-get install python3-colcon-common-extensions python3-numpy python3-yaml \
  python3-matplotlib python3-pytest libpcl-dev geographiclib-tools \
  ros-jazzy-mavros ros-jazzy-mavros-msgs ros-jazzy-ros-gz-bridge \
  ros-jazzy-rosbag2-py ros-jazzy-rosbag2-storage-mcap
sudo geographiclib-get-geoids egm96-5
```

ROS, Gazebo, zostavený ArduPilot a `ardupilot_gazebo` sú spoločné predpoklady
s A1, podľa [návodu A1](../../src/lrs_assignment1/README.md). Nový balík
nepoužíva `robot_localization`, scipy ani filter z externej knižnice.
Potrebujeme učiteľské modely, svet a nezmenený balík `localization_sensor_sim`:

```bash
git clone https://github.com/KocurMaros/LRS-URK.git "$HOME/LRS-URK"
git -C "$HOME/LRS-URK" checkout 3ae12cf9086f1cf3eb7f419b107fe487b98fc847
git clone --branch assignment2 https://github.com/Jagamacoding/LRS-URK.git "$HOME/lrs_submission"
cd "$HOME/lrs_submission"
ln -s "$HOME/LRS-URK/localization_sensor_sim" src/localization_sensor_sim
source /opt/ros/jazzy/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2
colcon build --packages-select localization_sensor_sim lrs_assignment1 lrs_localization \
  --executor sequential --symlink-install
source tools/environment.sh
colcon test --packages-select lrs_assignment1 lrs_localization --event-handlers console_direct+
colcon test-result --verbose
```

`tools/environment.sh` sa musí načítať v každom termináli. Cesty sa dajú zmeniť
premennými `LRS_URK_DIR`, `ARDUPILOT_DIR`, `ARDUPILOT_GAZEBO_DIR` pred načítaním.
Predvolené sú priečinky s týmito názvami v domovskom adresári. Na natívnom Linuxe
netreba nastavovať `GALLIUM_DRIVER=d3d12`. Všetky terminály musia mať rovnaké
`ROS_DOMAIN_ID` (predvolene 47) a `GZ_PARTITION`.

## Manuálne spustenie po termináloch

V každom termináli začať z koreňa student workspace a `source tools/environment.sh`.
Jeden seed musí byť rovnaký pre Gazebo aj učiteľský sensor launch.

Terminál 1 – svet (pre headless doplniť `-s`):

```bash
gz sim -r -v 3 --seed 42 "$LRS_URK_DIR/worlds/fei_lrs_gazebo_localization.world"
```

Terminál 2 – priamy SITL bez potreby MAVProxy. Nový pracovný priečinok zabraňuje
zdedeniu parametrov po predchádzajúcom experimente:

```bash
sitl_run="$(mktemp -d /tmp/lrs-sitl.XXXXXX)"
cd "$sitl_run"
"$ARDUPILOT_DIR/build/sitl/bin/arducopter" -S -I0 --model JSON --speedup 1 \
  --defaults "$ARDUPILOT_DIR/Tools/autotest/default_params/copter.parm,$ARDUPILOT_DIR/Tools/autotest/default_params/gazebo-iris.parm" \
  --home 48.15084570555732,17.072729745416016,150,0
```

Terminál 3 – MAVROS po spustení TCP portu SITL:

```bash
ros2 run mavros mavros_node --ros-args -p fcu_url:=tcp://127.0.0.1:5760
```

Terminál 4 – učiteľské senzory a bridge `/clock` (nespúšťať druhý clock bridge):

```bash
ros2 launch localization_sensor_sim localization_sensors.launch.py seed:=42
```

Terminál 5 – záznam, potom terminál 6 – vlastný systém:

```bash
mkdir -p runs
ros2 bag record -a --use-sim-time -o runs/manual42
```

```bash
ros2 launch lrs_localization mission.launch.py
# Príklad zmeny pred štartom, nie za behu:
# ros2 launch lrs_localization mission.launch.py speed:=0.4 tolerance:=0.3
```

Samotný odhad bez letu: `ros2 launch lrs_localization estimator.launch.py`.
`params_file:=/absolute/path/filter.yaml` mení YAML pri štarte mission launch.
Parametre sa načítavajú pri inicializácii; zmeny aplikovať novým štartom uzlov.
Pri pokuse o nový let treba reštartovať controller a čerstvý svet/SITL/senzory.

Kontrola a fault služby v ďalšom termináli:

```bash
ros2 topic echo /localization/filter_status
ros2 node info /localization_estimator
ros2 node info /mission_control
ros2 service call /localization/set_gps_enabled std_srvs/srv/SetBool '{data: false}'
ros2 service call /localization/set_gps_enabled std_srvs/srv/SetBool '{data: true}'
ros2 service call /localization/set_vo_enabled std_srvs/srv/SetBool '{data: false}'
ros2 service call /localization/set_vo_enabled std_srvs/srv/SetBool '{data: true}'
ros2 service call /localization/inject_gps_outlier std_srvs/srv/Trigger '{}'
```

Na presných 15 **simulačných** sekúnd použiť experiment skript; ručné `sleep 15`
meria reálny čas. Živý estimator loguje timeout/recovery a NIS odmietnutia.
Prerušenie controlleru: `ros2 service call /mission_control/abort std_srvs/srv/Trigger '{}'`.
Po ABORT sa nový let sám nespúšťa. Pri ručnom spustení najprv dokončiť LAND
a disarm, potom Ctrl+C ostatné terminály, recorder ukončiť Ctrl+C pre uloženie metadát.

## Prehrávanie bez letu

Rozbaliť vybraný `bag.tar.gz` podľa [výsledkov](validation.md). V nových
termináloch bez Gazebo/SITL/controlleru:

```bash
ros2 launch lrs_localization estimator.launch.py
```

```bash
ros2 bag play runs/unpacked/bag --clock 100 \
  --topics /localization/gps /localization/vo /localization/imu
```

Neprehrávame historický `/localization/estimate`, setpointy ani truth do systému.
Na číselné metriky a porovnanie s truth je určený samostatný offline postup
`replay_localization.py` → `evaluate_estimate.py`. Pri každom replay znovu
spustiť estimator, pretože simulačný čas začína od začiatku.

## Overené míľniky, 4. 12. 2026

- Ubuntu 24.04 vo WSL2, Jazzy, Gazebo Harmonic s GPU a ArduPilot SITL.
- A1 krátky let a pristátie: [baseline](baseline/).
- Charakterizácia: stojaci dron, vzlet, pohyb v štyroch smeroch, pristátie.
- Vlastný EKF, 11 Python testov; pôvodné 2 C++ testy A1 prechádzajú.
- Offline replay meraní seed 42 a 73 a umelých výpadkov.
- Úplné dva okruhy na vlastnom odhade, pristátie a odzbrojenie, seed 42.
- Rovnaká misia pri seede 73 so živým GPS/VO výpadkom a GPS outlierom.
  [Výsledky, grafy a záznamy](validation.md).
- Finálny GUI let z čistého checkoutu, seed 123: oba okruhy, všetky poruchy,
  pristátie a odzbrojenie za 84 sim s. Skutočný ROS replay tiež overený.

| Meranie | Seed 42 | Seed 73 |
|---|---:|---:|
| GPS frekvencia | 5 Hz | 5 Hz |
| VO frekvencia | 30 Hz | 30 Hz |
| IMU frekvencia | 100 Hz | 100 Hz |
| GPS smerodajná odchýlka xyz [m] | 0.600 / 0.592 / 0.923 | 0.577 / 0.584 / 0.853 |
| Maximálny relatívny drift VO [m] | 1.167 | 1.003 |
| Priemerný bias gyra v pokoji [rad/s] | −0.01704 | −0.02392 |
| EKF priestorová RMSE [m] | 0.255 | 0.262 |
| EKF yaw RMSE [°] | 2.43 | 0.69 |

Hodnoty EKF v tejto tabuľke sú prvé replay merania pred úpravou Q;
aktuálne letové overenie a revízie sú vo [výsledkoch](validation.md).

Pri opakovaní seedu 42 sú všetky prijaté GPS (120), VO (720) a IMU (2399)
správy vrátane značiek pred 24. simulačnou sekundou **bitovo zhodné v načítaných
číselných poliach**. Oba drony v tomto intervale stoja. Po začiatku rôznych
manévrov rovnaký seed nezaručuje rovnakú výslednú trajektóriu.
[Porovnanie hashov platných senzorových polí](results/repeat42/comparison.json)
sa reprodukuje nástrojom `tools/compare_recordings.py`.

Prvý offline fault replay: GPS od 42 do 57 s vynechané, VO od 65 do 68 s vynechané,
ďalšie GPS po 71 s posunuté o 6 m. Filter ostal konečný, nereštartoval sa,
odmietol jediný vložený outlier: NIS 117.49 > 16.266. RMSE 0.284 m.
Najväčšia zmena výstupnej polohy medzi vzorkami bola 0.572 m pri VO výpadku;
tento prípad motivoval overenú úpravu Q, opísanú vo výsledkoch. Žiadny výsledok nebol ručne vybratý
ako náhrada nepodareného behu.

Záznamy meraní obsahujú hlavičkové simulačné časy; grafy sú v sekundách simulácie.
Manifesty uvádzajú seed, zdrojový commit a aj necommitnutý stav pri zázname.
Pôvodné meracie lety vznikli počas vývoja nových nástrojov nad základom `dc4c31e`.

## Reprodukcia merania

Po zostavení a aktivovaní workspace, s nastavenými `LRS_URK_DIR`,
`ARDUPILOT_DIR`, Gazebo resource/plugin paths a ROS/Gazebo doménou:

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 tools/localization_experiment.py --seed 42
python3 tools/analyze_localization.py runs/characterization-s42-TIMESTAMP
python3 tools/localization_experiment.py --seed 73
python3 tools/localization_experiment.py --seed 42 --stationary-only
```

Automatizácia ovláda iba cez MAVROS stav, služby a setpointy. Merací let používa
časované malé rýchlostné manévre. Truth číta iba samostatná analýza po lete.
Každý experiment začína s čerstvým SITL nastavením v novom priečinku a ukončuje
vlastné procesy. `--gui` pridá okno Gazebo. `runs/` sa necommituje.

Rovnice a ROS schéma sú v [návrhu](design.md). Podrobné protokoly a rozsah
overenia vrátane čistého zostavenia sú vo [výsledkoch](validation.md).
Na vysvetlenie kódu a malú zmenu parametrov slúži [príprava na obhajobu](defence.md).
`readiness.json` je historický audit z 1. 12. pred implementáciou A2, nie aktuálny stav riešenia.
