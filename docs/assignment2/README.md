# Assignment 2 – drone localisation

Autoritatívne požiadavky: učiteľský `assignments/assignment2/localization.md`,
revízia `3ae12cf9086f1cf3eb7f419b107fe487b98fc847`.
Vývoj prebieha vo vetve `assignment2`; hotové A1 zostáva vo vetve `assignment1`.

## Overené míľniky, 4. 12. 2026

- Ubuntu 24.04 vo WSL2, Jazzy, Gazebo Harmonic s GPU a ArduPilot SITL.
- A1 krátky let a pristátie: [baseline](baseline/).
- Charakterizácia: stojaci dron, vzlet, pohyb v štyroch smeroch, pristátie.
- Vlastný EKF, 10 Python testov; pôvodné 2 C++ testy A1 prechádzajú.
- Offline replay meraní seed 42 a 73 a umelých výpadkov.
- Úplné dva okruhy na vlastnom odhade, pristátie a odzbrojenie, seed 42.
- Rovnaká misia pri seede 73 so živým GPS/VO výpadkom a GPS outlierom.
  [Výsledky, grafy a záznamy](validation.md).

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

Pri opakovaní seedu 42 sú všetky prijaté GPS (120), VO (720) a IMU (2399)
správy vrátane značiek pred 24. simulačnou sekundou **bitovo zhodné v načítaných
číselných poliach**. Oba drony v tomto intervale stoja. Po začiatku rôznych
manévrov rovnaký seed nezaručuje rovnakú výslednú trajektóriu.

Offline fault replay: GPS od 42 do 57 s vynechané, VO od 65 do 68 s vynechané,
ďalšie GPS po 71 s posunuté o 6 m. Filter ostal konečný, nereštartoval sa,
odmietol jediný vložený outlier: NIS 117.49 > 16.266. RMSE 0.284 m.
Najväčšia zmena výstupnej polohy medzi vzorkami bola 0.572 m pri VO výpadku;
tento prípad treba posúdiť aj v živom riadení. Žiadny výsledok nebol ručne vybratý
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

Rovnice a ROS schéma sú v [návrhu](design.md). Finálna kontrola nastavení,
čisté zostavenie a návod na obhajobu ešte prebiehajú.
