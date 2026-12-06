# Assignment 2 – drone localisation

Riešenie fúzuje GPS, vizuálnu odometriu a gyro vo vlastnom osemstavovom EKF
a používa tento odhad na autonómnu dvojokruhovú misiu. Autoritatívne požiadavky
sú v učiteľskom `assignments/assignment2/localization.md`, revízia
`3ae12cf9086f1cf3eb7f419b107fe487b98fc847`.
Vývoj prebieha vo vetve `assignment2`; hotové A1 zostáva vo vetve `assignment1`.

| Dokument | Obsah |
|---|---|
| [Návod na samostatné spustenie](running.md) | Windows/WSL, školský Linux, čisté Ubuntu, build, let s poruchami aj bez nich, samostatné terminály, výsledky a bežné problémy. |
| [Technický návrh](design.md) | Model, rovnice, súradnice, parametre, riadenie a dve schémy. |
| [Overenie a výsledky](validation.md) | Úspešné aj neúspešné pokusy, grafy, rosbagy, revízie a rozsah overenia. |
| [Príprava na obhajobu](defence.md) | Vysvetlenie hlavných rozhodnutí a malá zmena konfigurácie. |
| [ROS balík](../../src/lrs_localization/README.md) | Rozhrania estimatora a monitoru. |

## Rýchle spustenie

Na pripravenom Windows PC je v pôvodnom priečinku `LRS/setup` lokálny
`Spustit-A2.cmd`: dvojklik spustí celý test s poruchami. Let bez porúch
a ďalšie Windows možnosti sú v [časti 2 návodu](running.md#2-spustenie-na-tomto-windows-pc).

Na pripravenom a zostavenom Linux workspace:

```bash
cd "$HOME/lrs_submission"
# Ubuntu 22.04: export LRS_ROS_DISTRO=humble
source tools/environment.sh
python3 tools/localization_experiment.py --seed 42 --mission --faults --gui
```

Bez `--faults` sa vykoná normálny let. Na tomto PC vo WSL je workspace
`/home/lrs/lrs_ws` a pri priamom Linux spustení treba aj `export GALLIUM_DRIVER=d3d12`;
na natívnom Linuxe sa tento driver nenastavuje. Samostatný návod vysvetľuje
[prípravu a zostavenie](running.md#5-stiahnutie-a-zostavenie-riešenia)
aj [ručné spustenie po termináloch](running.md#7-ručné-spustenie-po-termináloch).

## Použitie AI a pôvod kódu

Nové časti A2 vznikali s rozsiahlym využitím AI (Codex): návrh a implementácia
EKF, ROS rozhrania, rozšírenie controlleru, testy, podporné nástroje a dokumentácia.
Existujúci základ A1 a učiteľský simulátor zostávajú odlíšené od týchto zásahov;
pri `mission_node.cpp` označenie spresňuje rozšírenie režimom A2.
Zdrojové súbory vrátane jednoduchých pomocných skriptov majú hlavičku podľa
pokynu v zadaní (`Copyright ... STU FEI URK`, `SPDX-License-Identifier: MIT`).
Označenie opisuje pomoc pri tvorbe riešenia; študent musí odovzdanému kódu rozumieť.

## Overené míľniky, 4.–6. 12. 2026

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
- Finálny náhodný seed 175126841, viditeľné Gazebo so softvérovým vykresľovaním:
  oba okruhy, GPS 15 s, VO 3 s, GPS outlier, pristátie a odzbrojenie za
  78.012 sim s. [Záznam a presné metriky](validation.md#finálny-overený-systém).
  Aktuálne zostavenie a testy: Jazzy 24, Humble 14, bez chýb.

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
