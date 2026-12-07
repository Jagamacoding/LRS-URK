# Zadanie 2 — návod na samostatné spustenie

Tento návod opisuje spustenie riešenia **Drone localisation** od prípravy
prostredia po kontrolu výsledku. Príkazy sú pre simuláciu Gazebo + ArduPilot
SITL. Controller A1 sa používa v režime `localization`, s vlastným EKF ako
zdrojom polohy. Pri automatickom behu netreba ručne aktivovať motory ani riadiť dron.

| Dokument | Obsah |
|---|---|
| [Prehľad A2](README.md) | Požiadavky, charakterizácia senzorov a odkazy na dôkazy. |
| [Technický návrh](design.md) | Rovnice filtra, súradnice, parametre, riadenie a diagramy. |
| [Overenie a výsledky](validation.md) | Konkrétne lety, presnosť, testy a rozsah overenia. |
| [Príprava na obhajobu](defence.md) | Čo vedieť vysvetliť a ako zmeniť parametre. |

## 1. Ktorý postup použiť

| Situácia | Postup |
|---|---|
| Tento pripravený Windows PC | Časť 2; prostredie je vo WSL distribúcii `LRS`. |
| Školský Linux/USB so simulátorom z A1 | Overiť verzie v časti 3, potom zostaviť riešenie podľa časti 5. |
| Čisté Ubuntu bez ROS a simulátora | Najprv jednorazová inštalácia v časti 4, potom časť 5. |
| Všetko už je zostavené | Bežné opakované spustenie je v časti 6. |
| Ručné spustenie jednotlivých procesov | Časť 7; alternatíva k automatickému spúšťaču. |

Učiteľská dokumentácia podporuje Ubuntu **24.04 + ROS Jazzy** a Ubuntu
**22.04 + ROS Humble**, v oboch prípadoch s **Gazebo Harmonic**. Kompletné lety
tohto riešenia sme overili na Ubuntu 24.04/Jazzy vo WSL2. Na Ubuntu 22.04/Humble
sme overili zostavenie a testy vlastných balíkov; celý let na konkrétnom školskom
USB Linuxe treba overiť prvým skúšobným behom. Verziu USB obrazu nepredpokladáme.

## 2. Spustenie na tomto Windows PC

### Najjednoduchšie spustenie

V Prieskumníkovi otvor:

```text
C:\Users\mrkva\Desktop\skola new\Ing\3. semester\LRS\setup
```

Dvojklikni na **`Spustit-A2.cmd`**. Je to lokálna kópia verzovaného
[tools/Run-A2.cmd](../../tools/Run-A2.cmd), pripravená pre tento PC.
Používa distribúciu WSL `LRS`, používateľa `lrs` a workspace `/home/lrs/lrs_ws`.
Na inom Windows PC tieto cesty a nainštalované prostredie automaticky nevzniknú.
Dvojklikový spúšťač používa kompatibilný GPU režim opísaný nižšie.
Bežný Linux postup v časti 6 používa predvolené vykresľovanie systému.

PowerShell spúšťač bez `-SoftwareRendering` aj dvojklikový spúšťač používajú na tomto WSL PC
**kompatibilný GPU režim**: samostatné okno Gazeba kreslí **Ogre 1 cez D3D12**,
zatiaľ čo server s pôvodnými učiteľskými senzormi používa **Ogre 2 cez llvmpipe**.
Tým sa oddelí vykresľovanie obrazu od servera. `-SoftwareRendering` ponechá
celé Gazebo na CPU. V oboch prípadoch sa použijú štyri llvmpipe vlákna pre
softvérovú časť a vypnuté vyhladzovanie GUI (`anti_aliasing=0`). Tento parameter
je podporovaný [API MinimalScene 8](https://gazebosim.org/api/gui/8/classplugins_1_1MinimalScene.html).
Profil žiada okno 900 × 600; maximalizácia môže zvýšiť záťaž softvérového zobrazenia.
Učiteľský svet, fyzika, merania, šum a riadenie sa týmito voľbami nemenia.

Otvorí sa Gazebo a spustí sa úplná misia so seedom 42, vrátane výpadku GPS,
VO a GPS outlieru. Najskôr sa inicializujú senzory a autopilot; dron preto
nevzlietne okamžite. Potom preletí dva okruhy a pristane. Spúšťač po vypnutí
motorov ukončí svoje procesy a vypíše výsledok. Celý beh na tomto PC môže
trvať približne **4–5 minút reálneho času**, samotný let približne 80–90 s simulácie.

Počas behu nespúšťaj druhú kópiu simulácie a nepozastavuj fyziku Gazeba.
Automatický spúšťač už zabezpečuje svet, SITL, MAVROS, senzory, estimator,
controller aj záznam; ďalšie terminály s tými istými procesmi netreba.

### Let bez porúch alebo s iným seedom

V PowerShelli spusti jeden z nasledujúcich príkazov:

```powershell
# Normálny let, bez umelých porúch:
& "C:\Users\mrkva\Desktop\skola new\Ing\3. semester\LRS\setup\Spustit-A2.ps1" -Seed 42 -NoFaults

# Úplný test s poruchami a iným seedom:
& "C:\Users\mrkva\Desktop\skola new\Ing\3. semester\LRS\setup\Spustit-A2.ps1" -Seed 123

# Viditeľný test so softvérovým vykresľovaním, overený na tomto PC:
& "C:\Users\mrkva\Desktop\skola new\Ing\3. semester\LRS\setup\Spustit-A2.ps1" -Seed 175126841 -SoftwareRendering

# Rovnaký test bez grafického okna Gazeba:
& "C:\Users\mrkva\Desktop\skola new\Ing\3. semester\LRS\setup\Spustit-A2.ps1" -Seed 73 -Headless
```

Predvolený PowerShell spúšťač poruchy zapína; `-NoFaults` ich vypne.
V konzole vypíše aj zvolený režim zobrazenia. Kompatibilná GPU cesta pri priamom
spustení vo WSL zodpovedá týmto prepínačom:

```bash
cd /home/lrs/lrs_ws
source tools/environment.sh
LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe LP_NUM_THREADS=4 \
  python3 tools/localization_experiment.py --seed 42 --mission --faults --gui \
  --gpu-gui --gui-engine ogre
```

`--gpu-gui` je voľba pre WSL/D3D12 a vyžaduje `--gui`. Na natívnom Linuxe
použi bežný postup v časti 6, bez tohto prepínača. `--gui-engine` mení iba
vykresľovač okna; učiteľský senzorový render engine zostáva pôvodný.

Zdroj je v [tools/Run-A2.ps1](../../tools/Run-A2.ps1). Ak lokálna kópia chýba,
vytvor ju z dostupného WSL workspace:

```powershell
Copy-Item '\\wsl.localhost\LRS\home\lrs\lrs_ws\tools\Run-A2.ps1' "$env:TEMP\Run-LRS-A2.ps1"
& "$env:TEMP\Run-LRS-A2.ps1" -Seed 42 -NoFaults
```

Windows môže nepodpísaný PowerShell skript priamo zo sieťovej WSL cesty blokovať;
preto sa používa lokálna kópia. Kvôli tomu netreba meniť systémovú execution policy.

### Kde sú súbory a výsledky

Zdrojový workspace otvoríš cez:

```text
\\wsl.localhost\LRS\home\lrs\lrs_ws
```

Pri štarte konzola vypíše `Run: /home/lrs/lrs_ws/runs/...`. Zodpovedajúci
priečinok vo Windows je pod `\\wsl.localhost\LRS\home\lrs\lrs_ws\runs`.
Obsah a kontrola výsledku sú v časti 8.

Ak sa nespustí ani WSL a vypíše `HCS/ERROR_NO_SYSTEM_RESOURCES`, najskôr rieš
štart WSL podľa časti 11. Takýto pokus ešte nespustil simuláciu.

## 3. Overenie školského Linuxu a potrebných ciest

V Linux termináli zisti systém a nainštalované ROS distribúcie:

```bash
cat /etc/os-release
ls /opt/ros
```

Vyber zodpovedajúce prostredie; spusti **iba jeden** z nasledujúcich príkazov:

```bash
# Ubuntu 24.04:
export LRS_ROS_DISTRO=jazzy

# Ubuntu 22.04, namiesto predchádzajúceho riadka:
# export LRS_ROS_DISTRO=humble
```

Potom načítaj ROS a over simulátor:

```bash
source "/opt/ros/$LRS_ROS_DISTRO/setup.bash"
printf 'ROS: %s\n' "$ROS_DISTRO"
gz sim --version
```

Gazebo Harmonic používa knižnicu `gz-sim` radu **8.x**. Jazzy a Humble
nemiešaj v jednom workspace; pre inú distribúciu použi samostatný checkout
a vlastné `build`, `install`, `log`.

Návod predpokladá nasledujúce umiestnenie; `$HOME` je domovský priečinok
aktuálneho Linux používateľa, nie pevne `/home/lrs`:

```text
$HOME/
├── LRS-URK/                     učiteľský Git repozitár, svet, modely a senzory
├── ardupilot/                   Git repozitár a zostavený ArduPilot SITL
├── ardupilot_gazebo/build/       plugin zostavený pre Gazebo Harmonic
└── lrs_submission/              náš Git repozitár, vetva assignment2
```

Na pripravenom školskom Linuxe over základné súbory:

```bash
ls "$HOME/LRS-URK/worlds/fei_lrs_gazebo_localization.world"
ls "$HOME/LRS-URK/localization_sensor_sim/package.xml"
ls "$HOME/ardupilot/build/sitl/bin/arducopter"
ls "$HOME/ardupilot_gazebo/build"
```

Ak sú priečinky inde, nastav ich skutočné cesty pred načítaním nášho prostredia:

```bash
# Príklad; nahraď skutočnými cestami na danom PC:
export LRS_URK_DIR="$HOME/LRS-URK"
export ARDUPILOT_DIR="$HOME/ardupilot"
export ARDUPILOT_GAZEBO_DIR="$HOME/ardupilot_gazebo"
```

Automatický experiment zapisuje Git revízie všetkých troch externých projektov.
Preto potrebuje ich **Git checkouty**, nie iba ZIP sveta alebo skopírovanú
binárku SITL. Existujúce pripravené projekty netreba inštalovať znova.

## 4. Jednorazová príprava čistého Ubuntu

Túto časť preskoč, ak školský Linux už má funkčné prostredie z A1.
Postup vychádza z učiteľského
[návodu na inštaláciu](https://github.com/KocurMaros/LRS-URK/blob/3ae12cf9086f1cf3eb7f419b107fe487b98fc847/README.md#installation).

Ak Git ešte nie je nainštalovaný:

```bash
sudo apt-get update
sudo apt-get install git
```

Ak ešte nemáš učiteľský repozitár v `~/LRS-URK`:

```bash
git clone https://github.com/KocurMaros/LRS-URK.git "$HOME/LRS-URK"
git -C "$HOME/LRS-URK" checkout 3ae12cf9086f1cf3eb7f419b107fe487b98fc847
```

Táto revízia bola použitá pri našom overení. Ak repozitár už existuje,
neklonuj ho znova do obsadeného priečinka; použi jeho cestu podľa časti 3.

Inštalátor spusti ako bežný používateľ, **bez `sudo` pred skriptom**:

```bash
cd "$HOME/LRS-URK"
bash scripts/install.sh
```

Skript si vyžiada sudo, keď ho potrebuje. Podľa verzie Ubuntu pripraví ROS,
Gazebo Harmonic, MAVROS, ArduPilot SITL, plugin, geografické dáta a modely.
Po dokončení podľa učiteľského návodu reštartuj počítač a otvor nový terminál.
Opäť vyber `LRS_ROS_DISTRO` podľa časti 3.

Doplň závislosti nášho workspace a analýzy:

```bash
sudo apt-get update
sudo apt-get install python3-colcon-common-extensions libpcl-dev \
  python3-numpy python3-yaml python3-matplotlib python3-pytest \
  geographiclib-tools "ros-${LRS_ROS_DISTRO}-mavros-msgs" \
  "ros-${LRS_ROS_DISTRO}-rosbag2-py" "ros-${LRS_ROS_DISTRO}-rosbag2-storage-mcap"
```

Učiteľský inštalátor vyberá bridge zodpovedajúci distribúcii: na Humble
`ros-humble-ros-gzharmonic`, na Jazzy `ros-jazzy-ros-gz`. Na Humble preto
nenahrádzaj tento krok ľubovoľným bridge zostaveným pre iné Gazebo.

Over geografické dáta MAVROS:

```bash
ls /usr/share/GeographicLib/geoids/egm96-5.pgm
```

Ak chýbajú, doplň ich cez `sudo geographiclib-get-geoids egm96-5`.
Konkrétne revízie externých projektov použité pri našich meraniach sú uvedené
v [protokole a manifestoch](validation.md); inštalácia na ďalšom PC sa potvrdí
prvým skúšobným letom, nie iba úspešným dokončením inštalátora.

## 5. Stiahnutie a zostavenie riešenia

V Linux termináli, s vybraným `LRS_ROS_DISTRO` z časti 3:

```bash
git clone --branch assignment2 \
  https://github.com/Jagamacoding/LRS-URK.git "$HOME/lrs_submission"
cd "$HOME/lrs_submission"

export LRS_URK_DIR="${LRS_URK_DIR:-$HOME/LRS-URK}"
ln -s "$LRS_URK_DIR/localization_sensor_sim" src/localization_sensor_sim
source "/opt/ros/$LRS_ROS_DISTRO/setup.bash"

export CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2
colcon build --packages-select localization_sensor_sim lrs_assignment1 lrs_localization \
  --executor sequential --symlink-install

source tools/environment.sh
ros2 pkg executables lrs_localization
ros2 pkg executables lrs_assignment1
```

Pri inom umiestnení učiteľského repozitára nastav jeho skutočnú cestu podľa
časti 3; blok vyššie iba dopĺňa predvolenú cestu, ak nebola nastavená.
Odkaz na senzory sa vytvára iba raz. Ak už `src/localization_sensor_sim`
existuje, najprv skontroluj jeho cieľ cez `readlink -f src/localization_sensor_sim`.
Učiteľský balík nekopíruj do našej implementácie filtra a neupravuj jeho šum.

Očakávané programy sú `estimator`, `sensor_monitor` a v balíku A1 aj
`mission_node`. Ak build zlyhá, nepokračuj letom na starých binárkach.
Priečinky `build`, `install`, `log` sa zostavujú na danom Linuxe; neprenášajú
sa z Windows ani z inej ROS distribúcie.

Pri aktualizácii už existujúceho nášho checkoutu použi namiesto `git clone`:

```bash
cd "$HOME/lrs_submission"
git switch assignment2
git pull --ff-only
```

Potom zopakuj zostavenie a načítanie prostredia z bloku vyššie.

## 6. Bežné automatické spustenie na Linuxe

V každom novom termináli načítaj prostredie. Príklad pre predvolené cesty:

```bash
cd "$HOME/lrs_submission"
# Na Ubuntu 22.04 pred source: export LRS_ROS_DISTRO=humble
source tools/environment.sh

# Normálny let bez porúch:
python3 tools/localization_experiment.py --seed 42 --mission --gui
```

Pre úplný test zadania, namiesto posledného príkazu:

```bash
python3 tools/localization_experiment.py --seed 42 --mission --faults --gui
```

Pre iný seed alebo beh bez grafického okna:

```bash
python3 tools/localization_experiment.py --seed 123 --mission --faults --gui
python3 tools/localization_experiment.py --seed 73 --mission --faults
```

Tieto príkazy spúšťaj jednotlivo, po dokončení predchádzajúceho behu.
Linux spúšťač zapína poruchy **iba s `--faults`**; bez `--gui` beží Gazebo
ako server bez okna. Rovnaký seed sa automaticky odovzdá svetu aj senzorom.
Skript začne s čerstvým SITL nastavením v novom priečinku a ukladá celý priebeh.
Pri `--gui` použije aj našu prezentačnú konfiguráciu kamery
`src/lrs_localization/config/mission_gui.config`, ktorá zaberá oblasť letu.
Mení iba zobrazenie, nie svet, šum senzorov alebo riadenie.

`source tools/environment.sh` načíta ROS a náš install, nastaví zdroje/modely,
plugin, ROS/Gazebo doménu a jedno vlákno pre malé NumPy matice. Pri iných cestách
treba v novom termináli zopakovať aj ich exporty z časti 3.
Na **natívnom Linuxe nenastavuj `GALLIUM_DRIVER=d3d12`**; to je nastavenie pre
Windows/AMD WSL. Pre priamy GPU beh v našom WSL použi príkaz z časti 2
s `--gpu-gui --gui-engine ogre`: server a viewer dostanú rozdielne grafické
prostredia. Samotné globálne nastavenie `GALLIUM_DRIVER=d3d12` nie je tento
kompatibilný postup.

### Samostatné meranie senzorov

Meranie na stojacom drone bez aktivácie motorov:

```bash
python3 tools/localization_experiment.py --seed 42 --stationary-only --gui
```

Krátke charakterizačné státie, vzlet, pohyby a pristátie bez našej dvojokruhovej misie:

```bash
python3 tools/localization_experiment.py --seed 42 --gui
```

Charakterizácia používa časované rýchlostné manévre. Nie je náhradou dôkazu
letu na vlastnom EKF; na ten slúži `--mission`.

## 7. Ručné spustenie po termináloch

Toto je alternatíva k automatickému spúšťaču z časti 6. Začni s novým svetom
a vypnutými motormi. V **každom** termináli najskôr vykonaj spoločný úvod:

```bash
cd "$HOME/lrs_submission"
# Ubuntu 22.04: export LRS_ROS_DISTRO=humble
source tools/environment.sh
export ROS_DOMAIN_ID=47
export GZ_PARTITION=lrs_assignment2
```

Pri iných cestách použi svoje exporty z časti 3. Pre tento ručný postup
v našom WSL pridaj v každom termináli nasledujúce nastavenie; na natívnom
Linuxe ho vynechaj:

```bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe LP_NUM_THREADS=4
```

Ručný postup tak vo WSL používa CPU zobrazenie. Pre oddelený GPU viewer
použi automatický postup v časti 2.
Proces z každého terminálu nechaj bežať a ďalší spusti v novom termináli.

### Terminál 1 — Gazebo svet

```bash
gz sim -r -v 3 --seed 42 \
  --gui-config "$PWD/src/lrs_localization/config/mission_gui.config" \
  "$LRS_URK_DIR/worlds/fei_lrs_gazebo_localization.world"
```

Použi práve lokalizačný svet, nie pôvodný indoor svet z A1. `-r` zapína beh
fyziky; pre server bez grafického okna pridaj `-s`.

### Terminál 2 — ArduPilot SITL

```bash
sitl_run="$(mktemp -d /tmp/lrs-sitl.XXXXXX)"
cd "$sitl_run"
"$ARDUPILOT_DIR/build/sitl/bin/arducopter" -S -I0 --model JSON --speedup 1 \
  --defaults "$ARDUPILOT_DIR/Tools/autotest/default_params/copter.parm,$ARDUPILOT_DIR/Tools/autotest/default_params/gazebo-iris.parm" \
  --home 48.15084570555732,17.072729745416016,150,0
```

Čerstvý pracovný priečinok zabraňuje prevzatiu EEPROM a parametrov po starom
lete. Priamy TCP postup nepotrebuje MAVProxy a zodpovedá automatickému experimentu.
Počkaj na spustenie portu 5760; pri čakaní na MAVROS môže SITL vypisovať
`Waiting for connection`.

### Terminál 3 — MAVROS

```bash
ros2 run mavros mavros_node --ros-args -p fcu_url:=tcp://127.0.0.1:5760
```

Po nadviazaní spojenia musí `/mavros/state` obsahovať `connected: true`.
Nemixuj tento postup s druhým SITL alebo iným MAVROS na UDP porte 14550.

### Terminál 4 — učiteľské senzory a čas

```bash
ros2 launch localization_sensor_sim localization_sensors.launch.py seed:=42
```

Seed musí byť rovnaký ako pri Gazebe. Tento launch už spúšťa aj bridge
`/clock`; ďalší clock bridge z návodu A1 nespúšťaj.

### Terminál 5 — záznam pred vzletom

```bash
mkdir -p runs
ros2 bag record -a --use-sim-time -o runs/manual42
```

Výstup `runs/manual42` nesmie existovať. Pre nový pokus vyber iný názov.
Recorder čaká na simulačný čas a zostáva zapnutý až do pristátia a vypnutia motorov.

### Terminál 6 — vyber jeden spôsob spracovania

**Iba kontrola senzorov, bez vzletu:**

```bash
ros2 run lrs_localization sensor_monitor --ros-args -p use_sim_time:=true
```

Monitor vypisuje rámce, počty, chyby a prijaté frekvencie podľa značiek.
Očakávanie bez výpadkov je približne GPS 5 Hz, VO 30 Hz a IMU 100 Hz.

**Iba vlastný odhad, bez vzletu:**

```bash
ros2 launch lrs_localization estimator.launch.py
```

Po prijatí 100 GPS vzoriek, približne 20 simulačných sekundách na stojacom drone,
sa inicializuje filter a začne publikovať `/localization/estimate`.
Samotný estimator dron nearmuje. Controller potom čaká ďalších 20 sim s
na inicializáciu autopilota; dlhšie predletové čakanie je očakávané.

**Úplná misia na vlastnom odhade:**

```bash
ros2 launch lrs_localization mission.launch.py
```

Tento launch už spúšťa estimator aj controller; samostatný estimator preto
pred jeho štartom ukonči. Controller zachytí prvý platný odhad ako origin,
počká na inicializáciu autopilota, vzlietne do približne 2 m, preletí dvakrát
relatívne ENU `(0,0) → (0,−4) → (2.5,−4) → (2.5,0) → (0,0)` a pristane.
Počas navigácie používa horizontálnu rýchlosť najviac 0,5 m/s.

Pre malú zmenu pred novým štartom:

```bash
ros2 launch lrs_localization mission.launch.py speed:=0.4 tolerance:=0.3
```

Vlastný YAML filtra sa vyberá argumentom `params_file:=/absolute/path/filter.yaml`.
Parametre sa načítavajú pri štarte; samotné `ros2 param set` počas letu
nepoužívaj ako náhradu nového štartu s konfiguráciou.

### Ďalší terminál — sledovanie a poruchy

Po spoločnom úvode môžeš jednotlivo spustiť:

```bash
ros2 topic echo /mission_control/state
ros2 topic echo /mavros/state
ros2 topic echo /localization/filter_status
ros2 node info /localization_estimator
ros2 node info /mission_control
```

Každý `echo` beží, kým ho neukončíš Ctrl+C. Estimator smie odoberať iba
tri verejné senzory a systémový čas; controller vlastný odhad a MAVROS state.
`/clock` a prípadné `/parameter_events` sú systémové témy, nie ďalšie polohové senzory.

Na ručné vyvolanie jednotlivých porúch:

```bash
ros2 service call /localization/set_gps_enabled std_srvs/srv/SetBool '{data: false}'
ros2 service call /localization/set_gps_enabled std_srvs/srv/SetBool '{data: true}'

ros2 service call /localization/set_vo_enabled std_srvs/srv/SetBool '{data: false}'
ros2 service call /localization/set_vo_enabled std_srvs/srv/SetBool '{data: true}'

ros2 service call /localization/inject_gps_outlier std_srvs/srv/Trigger '{}'
```

Sú to samostatné kroky: vypnutie a zapnutie nekopíruj ako jeden okamžitý blok,
ak chceš skúšať trvajúci výpadok. Presných 15 **simulačných** sekúnd GPS a 3 s VO
automaticky zabezpečí režim `--mission --faults` z časti 6. `sleep 15` meria
reálny čas a pri pomalej simulácii nedá 15-sekundový simulačný výpadok.

## 8. Ako rozpoznať úspešný beh a vyhodnotiť výsledok

Úspešný automatický let má postup `TAKEOFF`, navigačné ciele 1 až 8, `LAND`
a nakoniec **`MISSION_DONE` / `DONE`**. V `manifest.json` očakávaj
**`passed: true`** a **`final_armed: false`**. `ABORT` ani samotná úspešná
odpoveď služby na LAND nie sú dôkazom dokončenej misie.

Automatický spúšťač vypíše priečinok `Run: ...`, napríklad:

```text
runs/mission-faults-s42-20261205-120000/
├── manifest.json            výsledok, seed, revízie, udalosti a časy
├── mission.log              estimator a controller
├── sensors.log, monitor.log senzory a ich kontroly
├── gazebo.log, sitl.log, mavros.log
├── gazebo_gui.log           samostatný GPU viewer, iba v kompatibilnom režime
├── subscriptions.json       odbery estimatora a controlleru počas letu
└── bag/                     metadata.yaml a zaznamenané ROS správy
```

Pre normálny let je predpona `mission-`, pre úplný fault test `mission-faults-`.
Priečinky vznikajú automaticky a pri ďalšom spustení sa nevynulujú.
Nasledujúci príklad nahraď skutočným názvom z výpisu `Run:`:

```bash
cd "$HOME/lrs_submission"
source tools/environment.sh
a2_run="runs/mission-faults-s42-20261205-120000"

python3 tools/analyze_flight.py "$a2_run"
```

Vzniknú `flight.png`, `flight.json`, `evaluation.png`, `evaluation.json`
a `estimate.csv`. Prvý graf ukazuje trasu, výšku, rýchlostné príkazy a poruchy;
druhý chybu odhadu voči truth, kovarianciu a bias. Ground truth číta iba
offline analýza, nikdy estimator ani controller počas letu.

Pre charakterizačný beh použi namiesto `analyze_flight.py`:

```bash
python3 tools/analyze_localization.py runs/characterization-s42-SKUTOCNY_CAS
```

`analyze_flight.py` potrebuje kompletnú misiu a manifest od automatického
spúšťača. Samostatný ručne nahraný `runs/manual42` taký manifest nemá;
na vyhodnotenie jeho senzorov cez aktuálny filter použi replay z časti 10.
Rosbag je záznam správ, nie automaticky video Gazebo okna.

## 9. Prerušenie a ďalší pokus

V termináli s načítaným prostredím a rovnakou doménou:

```bash
ros2 service call /mission_control/abort std_srvs/srv/Trigger '{}'
```

Controller zastaví setpointy a pri dostupnom spojení, aktívnych motoroch
a GUIDED požiada o LAND. Sleduj `/mavros/state` až po `armed: false`.
Po ABORT sa controller sám nevráti do IDLE a experiment sa neoznačí ako úspešný.

Ak treba pri zachovanom spojení vyžiadať pristátie priamo:

```bash
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: 'LAND'}"
```

Pri automatickom behu spúšťač po zistení ABORT skúsi pristátie a ukončí
svoje procesy. Pri ručnom spustení po pristátí a disarm najskôr ukonči recorder
cez Ctrl+C, aby zapísal metadáta, potom ostatné terminály. Samotné zatvorenie
okna Gazeba alebo Ctrl+C v controlleri nie je príkaz na pristátie.

Ďalší pokus spusti ako čerstvú simuláciu, senzory a uzly. Controller si musí
znova zachytiť origin a estimator začať s novým simulačným časom. Automatický
spúšťač tento postup vykonáva pri každom novom volaní.

## 10. Testy a prehrávanie bez simulátora

Matematické a C++ testy nepotrebujú Gazebo, SITL ani bežiaci MAVROS:

```bash
cd "$HOME/lrs_submission"
source tools/environment.sh
colcon test --packages-select lrs_assignment1 lrs_localization localization_sensor_sim \
  --event-handlers console_direct+
colcon test-result --verbose
```

Na overenom Jazzy checkoute prešlo 23 testov: 11 vlastný Python, 2 A1 C++,
10 učiteľské senzory. Na Humble boli overené oba vlastné balíky s 13 testami.
Ak sa objavia len dva C++ testy, ešte to nepotvrdzuje spustenie Python testov;
riešenie konfliktov pytest je v časti 11 a v [protokole](validation.md).

### Offline číselná analýza vlastného bagu

Bez controlleru a autopilota, napríklad pre ručný záznam `runs/manual42`:

```bash
python3 tools/replay_localization.py runs/manual42 --output runs/manual42-evaluation
python3 tools/evaluate_estimate.py runs/manual42 runs/manual42-evaluation
```

Prvý program číta iba senzory a počíta nový odhad s aktuálnymi parametrami.
Až druhý ho porovná s nahraným `/evaluation/ground_truth`; v bagu musí byť
táto téma zaznamenaná. Pri iných parametroch výsledok nemusí byť numericky
rovnaký ako historický živý odhad v bagu.

### ROS replay dodaného úspešného letu

Najskôr rozbaľ náš záznam:

```bash
mkdir -p runs/unpacked-gui123
tar -xzf docs/assignment2/results/final-gui123/bag.tar.gz -C runs/unpacked-gui123
```

Bez bežiacej simulácie spusti dva nové terminály. V oboch načítaj workspace
a potom nastav `export ROS_DOMAIN_ID=49`. V prvom spusti:

```bash
ros2 launch lrs_localization estimator.launch.py
```

V druhom:

```bash
ros2 bag play runs/unpacked-gui123/bag --clock 100 \
  --topics /localization/gps /localization/vo /localization/imu
```

Prehrávajú sa iba tri vstupné senzory a generovaný čas. Historické setpointy,
historický odhad a truth sa nepublikujú späť do riadenia. Nie je to nový let
v Gazebe. Pred ďalším prehratím reštartuj estimator, pretože čas začína znova.

Alternatívou k týmto dvom procesom je samostatná kontrola, ktorá ich spustí
a ukončí sama. Najprv ukonči ručne spustený estimator a player:

```bash
ROS_DOMAIN_ID=49 python3 tools/check_ros_replay.py runs/unpacked-gui123/bag \
  --output runs/replay-check
```

Tento kontrolný nástroj je určený pre fault bag s GPS outlierom. Výsledok
`replay_check.json` má mať `passed: true` a `invalid: 0`.

## 11. Bežné problémy

| Príznak | Čo skontrolovať |
|---|---|
| Windows: `HCS/ERROR_NO_SYSTEM_RESOURCES` ešte pred otvorením Gazeba | WSL sa nespustilo. Ulož prácu, zatvor náročné aplikácie; pri opakovanej chybe reštartuj Windows. Kvôli tomu nemeň naslepo limity WSL. |
| Windows: skript nie je podpísaný / nedá sa spustiť zo sieťovej cesty | Použi lokálny `setup/Spustit-A2.cmd` alebo lokálnu kópiu PowerShell skriptu podľa časti 2. |
| `No such file` pri `source /opt/ros/...` | Verziu Ubuntu/ROS a výber Jazzy alebo Humble podľa časti 3. |
| `Package ... not found` | Úspešný build a `source tools/environment.sh` v danom termináli; odkaz na učiteľský senzorový balík. |
| `not a git repository` pri automatickom experimente | Náš workspace aj externé projekty musia byť Git checkouty kvôli manifestu revízií. |
| Gazebo nenačíta svet alebo modely | Lokalizačný svet v učiteľskom repozitári, modely/Git LFS a `LRS_URK_DIR`. |
| Chýba `ArduPilotPlugin` alebo nesedí verzia knižnice | Harmonic 8.x a plugin zostavený pre túto verziu; `ARDUPILOT_GAZEBO_DIR` a plugin path. |
| MAVROS hlási chýbajúci geoid | Dáta `egm96-5.pgm` podľa časti 4. |
| `SITL TCP did not start` / MAVROS sa nepripojí | Zostavený `arducopter`, čerstvý SITL, voľný port 5760 a log `sitl.log`; žiadna druhá simulácia. |
| Dron po štarte čaká | Prvé GPS/VO/IMU a čas; potom sa čaká ešte 20 simulačných sekúnd na inicializáciu autopilota. |
| Nerastie `/clock` / filter stojí | Bežiaci svet bez pauzy, senzorový bridge a zhodná `GZ_PARTITION`. |
| `Freshness` / `ABORT` | Veky vo `mission.log`, prijímanie `/mavros/state` a `/localization/estimate`, rovnakú ROS doménu. Nezakrývaj príčinu len zvýšením timeoutu. |
| Po GPS výpadku frekvencia monitora vyzerá nižšia | Súhrnná frekvencia zahŕňa celý interval vrátane úmyselne vynechaných správ; bezvýpadkové frekvencie meraj osobitne. |
| `analyze_flight.py` nemá manifest alebo kompletné ciele | Použi adresár úspešného automatického mission behu; pre ručný bag použi offline replay. |
| Pytest/plugin chyba alebo iba dva objavené testy | Konflikt globálnych pip balíkov; izolovaný postup s pytest 7.4.4/setuptools 68.2.2 je v [overení](validation.md#zostavenie-a-testy-v-dvoch-ros-distribúciách). |

Návod, runtime rozhrania a príkazy vychádzajú zo zdrojov vo vetve `assignment2`.
Historické merania a nové spustenie rozlišuj podľa manifestu; neskoršia úprava
dokumentácie sama osebe neznamená nový meraný let.
