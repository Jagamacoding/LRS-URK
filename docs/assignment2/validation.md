# Overenie a záznamy

## Finálny overený systém

### Kompatibilné GPU spúšťanie vo WSL — 7. 12. 2026

[Úplný viditeľný let so seedom 150](results/gpu-compatibility-seed150/) používa
čistý runtime commit `8456496cd432d09acc521915ce94cb0152ff7e3f`. Okno Gazeba beží
v samostatnom procese cez **Ogre 1 / D3D12 / AMD Radeon RX 6600M**. Pôvodný
učiteľský senzorový server zostáva na **Ogre 2 / llvmpipe**, so štyrmi vláknami.
GUI má vypnuté vyhladzovanie. Odhad, riadiaci zákon, svet a korupcia senzorov
sa oproti predchádzajúcemu riešeniu nezmenili.

Let dokončil ciele 0–8, GPS/VO výpadky, odmietnutie outlieru a pristátie:
**DONE, disarmed**, 81.024 sim s od vzletu, priemerná skutočná výška 1.968 m,
maximum 2.142 m, priestorová RMSE 0.171 m. Samostatný GUI proces skončil
s kódom 0. Počas testu nebol zaznamenaný žiadny nový Windows Display event 4101
(reset ovládača); vykreslený obraz bol skontrolovaný a zostal čitateľný.
[Protokol vykresľovačov a časov](results/gpu-compatibility-seed150/rendering.json)
obsahuje skutočné GL_RENDERER reťazce oboch procesov.

| Režim na tomto PC, seed 150 | Celý experiment [reálne s] |
|---|---:|
| Pôvodné softvérové vykresľovanie | 491.763 |
| Odľahčené softvérové vykresľovanie | 332.659 |
| Kompatibilný GPU viewer | 297.630 |

Ide o samostatné úspešné behy; zaťaženie PC, veľkosť okna a ručný pohyb kamery
ovplyvňujú čas. Tabuľka nepredstavuje meranie FPS ani garantovaný výkon.
Windows spúšťače teraz predvolene používajú kompatibilný GPU viewer;
`-SoftwareRendering` zostáva alternatíva. Bežný natívny Linux postup sa nemení.
Po úprave prebehlo aj zostavenie balíka a všetkých **24 testov na Jazzy**
bez chýb; [výpis testov](results/gpu-compatibility-seed150/test-results.log).

### Dlhšia inicializácia originu — finálna úprava 6. 12. 2026

Runtime commit **`718e160585cc54cfe8e17a9f811cb08f4e569b03`** priemeruje pred prvým
výstupom 100 GPS vzoriek namiesto 15. Parameter výšky zostáva **2.0 m** nad
prvým odhadnutým originom; žiadny odhad ani controller nečítajú truth.
Zmena znižuje štatistickú chybu počiatočného priemeru a nemení rovnice EKF,
riadiaci zákon, hluk senzorov ani ich kovariancie. Cenou je asi 20 sim s
čakania na GPS priemer a následných 20 sim s na prípravu autopilota.

Všetky tri nové lety štartovali s čistým Git statusom, absolvovali ciele 0–8,
15-sekundový GPS výpadok, 3-sekundový VO výpadok a GPS outlier a skončili
**DONE, disarmed**, bez resetu filtra a bez manuálneho riadenia.

| Meranie | [Seed 42](results/altitude-seed42/) | [Seed 175126841](results/altitude-seed175126841/) | [Nový náhodný seed 24370760](results/altitude-seed24370760/) |
|---|---:|---:|---:|
| Gazebo | bez GUI | bez GUI | viditeľné GUI, llvmpipe |
| Vzlet až DONE [sim s] | 79.011 | 79.002 | 80.025 |
| Priemerná skutočná výška [m] | 1.873 | 2.194 | 2.064 |
| Maximálna skutočná výška [m] | 2.116 | 2.514 | 2.214 |
| Priestorová RMSE EKF [m] | 0.218 | 0.247 | 0.228 |
| Yaw RMSE [°] | 3.32 | 0.91 | 1.73 |
| Návrat voči skutočnému štartu XY [m] | 0.044 | 0.112 | 0.274 |
| Najväčší krok odhadu [m] | 0.158 | 0.235 | 0.505 |
| Odmietnuté GPS | 1 | 2 | 1 |
| Neplatné / neskoré / duplicitné merania | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 |

Pri seede 175126841 bola pred úpravou priemerná skutočná výška 1.612 m;
po úprave je 2.194 m. Dlhšie predletové čakanie posúva let do inej časti tej
istej šumovej stopy: porovnávame výsledné správanie systému, nie identické
merania počas pohybu. Výška stále závisí od chyby odhadu a driftu VO; presné
2 m nad fyzickou podlahou nie sú garantované. Pri tomto seede bolo maximum
2.514 m. Pri novom seede 24370760 vznikla pri obnovení VO medzi 84.27–84.29
sim s korekcia odhadu veľkosti 0.505 m, najmä v Z. Ide o korekciu EKF po
tracking loss; nie je to fyzický skok dronu, reset ani prijatie GPS outlieru.
Je to viditeľná hranica plynulosti tohto jednoduchého modelu a ostáva v zázname.

![Finálny náhodný seed 24370760](results/altitude-seed24370760/flight.png)

Aktuálny čistý checkout prešiel zostavením a testami na oboch distribúciách:
[Jazzy: 24 testov](results/build-jazzy-altitude/verification.json),
[Humble: 14 testov](results/build-humble-altitude/verification.json),
bez chýb a bez preskočených testov. Celé fyzikálne lety sú overené na Jazzy
vo WSL2; úplný let na spolužiakovom alebo školskom Humble PC treba vyskúšať
samostatne. Každý odkaz na let obsahuje aj komprimovaný rosbag a manifest.

### Predchádzajúci beh s kratšou inicializáciou — seed 175126841

Predchádzajúci viditeľný beh zo **6. 12. 2026**, nový náhodne zvolený seed **175126841**,
runtime commit `76e3f79d5e0eddbb88c98352b94139bf81d5065a`, prázdny Git status
pri štarte, Jazzy vo WSL2. Gazebo používalo softvérové vykresľovanie `llvmpipe`;
pozorovaný obraz počas letu bol čitateľný. [Úplný záznam](results/final-seed175126841/)
obsahuje rosbag, manifest, grafy, logy a odpočet živých ROS subscriptions.

| Výsledok | Hodnota |
|---|---:|
| Stav | DONE, disarmed; oba okruhy, ciele 0 až 8 |
| Vzlet až DONE | 78.012 sim s |
| Celý experiment vrátane čakania/cleanup | 215.360 reálnych s |
| Priestorová / yaw RMSE | 0.224 m / 0.92° |
| Najväčší krok odhadu | 0.238 m |
| Priemerná / maximálna skutočná výška pri navigácii | 1.612 / 1.861 m |
| Najväčšia pravá vzdialenosť od cieľa pri prechode rohom | 0.366 m |
| Návrat voči skutočnému počiatočnému XY | 0.117 m |
| Maximálny horizontálny príkaz | 0.5 m/s |
| Odmietnuté GPS | 2 |
| Neplatné / neskoré / duplicitné merania | 0 / 0 / 0 |
| Minimálna vlastná hodnota konečného P | 3.20 × 10⁻⁷ > 0 |

GPS výpadok 39.688–54.689 trval **15.001 sim s**, VO výpadok
62.690–65.694 trval **3.004 sim s**. GPS outlier sa vyžiadal pri 57.690 sim s.
Filter ani misia sa nereštartovali. Riadená výška je 2 m nad prvým odhadnutým
originom, ktorého Z bolo −0.249724 m; cieľové Z je preto 1.75028 m. Šum
počiatočného odhadu a chyba filtra sa prejavia aj na skutočnej výške. Tento beh
nedokazuje presné držanie 2 m nad fyzickou podlahou.

![Finálny let seed 175126841](results/final-seed175126841/flight.png)

Aktuálna úprava vzletu bola zostavená a otestovaná na Jazzy: **24 testov**
(11 vlastný Python, 3 C++, 10 učiteľské senzory), bez chýb. Čistý checkout
commitu `76e3f79` na Ubuntu 22.04/Humble prešiel zostavením a **14 testami**
(11 Python, 3 C++), [protokol](results/build-humble-final/verification.json).
Nový C++ test overuje odovzdanie vzletu do riadenia rýchlosťou podľa odhadu.
Úplný fyzikálny let na Humble ani na spolužiakovom PC tým nie je overený.

### Predchádzajúci finálny beh — seed 123

Runtime zdroje `03af5e047c19d683be8cca36e82970587ca7e2a2`, čistý checkout
z GitHubu, Jazzy vo WSL2, **viditeľné Gazebo GUI**, nový seed 123.
[Celý úspešný záznam a protokol](results/final-gui123/) obsahuje oba okruhy,
živé fault služby, návrat, pristátie, disarm a čisté ukončenie vlastných uzlov.
Výsledky vznikli bez manuálneho riadenia a bez zmeny runtime zdrojov počas behu.

| Výsledok | Hodnota |
|---|---:|
| Stav | DONE, disarmed; ciele 0 až 8 |
| Vzlet až DONE | 84.020 sim s |
| Celý experiment vrátane čakania/cleanup | 239.883 reálnych s |
| EKF priestorová RMSE voči truth | 0.241 m |
| Yaw RMSE | 2.23° |
| Najväčší krok odhadu | 0.216 m |
| Priemerná / maximálna skutočná výška pri navigácii | 2.096 / 2.259 m |
| Najväčšia pravá vzdialenosť od cieľa pri prechode rohom | 0.550 m |
| Návrat voči skutočnému počiatočnému XY | 0.484 m |
| Maximálny horizontálny príkaz | 0.5 m/s |
| Odmietnuté GPS | 1, NIS 76.431 > 16.266 |
| Neplatné merania / neskoré merania | 0 / 0 |
| Minimálna vlastná hodnota konečného P | 3.19 × 10⁻⁷ > 0 |

GPS bolo vypnuté 42.511–57.512 sim s, teda **15.001 sim s**, počas ktorých
uplynulo 30.481 reálnych s. VO výpadok 65.513–68.514 sim s trval
**3.001 sim s** a 7.117 reálnych s. Outlier sa vyžiadal pri 60.513 sim s.
Obnovenie správ nemalo za následok reset filtra ani misie.

Origin je prvý odhad, nie truth štart. Pri tomto seede má už počiatočný GPS
priemer približne 0.38 m chybu X; preto návrat ku správnemu odhadnutému originu
nemusí skončiť presne na fyzickej štartovej súradnici. Tieto dve metriky sa
nezamieňajú. Maximálna chyba v rohu a drift sú priznané, nie filtrované z výsledkov.

![Finálny GUI let](results/final-gui123/flight.png)

Záznam sa prehral aj cez skutočný ROS estimator na oddelenej doméne 49,
bez Gazebo a autopilota, iba tromi povolenými témami a generovaným `/clock`.
[Protokol replay](results/ros-replay/replay_check.json): 5380 monotónnych odhadov,
žiadny neplatný výstup, konečné X/P a odmietnutie nahraného outlieru.

```bash
ROS_DOMAIN_ID=49 python3 tools/check_ros_replay.py PATH_TO_FAULT_BAG --output runs/ros-replay
```

## Prvé úplné fyzikálne lety

Zdroj riadenia a filtra: `203ff927f9631fda537efbf57b99d4f24375303f`.
Samostatný offline evaluator bol doplnený po prvom lete. Manifest každého behu
uchováva skutočný stav Gitu v čase štartu, nie dodatočne prepísaný hash.

| Beh | Seed 42 bez porúch | Seed 73 so živými poruchami |
|---|---:|---:|
| Výsledok | DONE, disarmed | DONE, disarmed |
| Úplné ciele | 0 až 8, dva okruhy | 0 až 8, dva okruhy |
| Vzlet až DONE [sim s] | 81.038 | 81.012 |
| Navigácia po trase [sim s] | 60.816 | 60.754 |
| Priestorová chyba EKF RMSE [m] | 0.266 | 0.245 |
| Yaw RMSE [°] | 2.87 | 0.65 |
| Priemerná skutočná letová výška [m] | 1.803 | 1.909 |
| Maximálna skutočná letová výška [m] | 1.842 | 2.378 |
| Návrat voči skutočnému štartu XY [m] | 0.191 | 0.301 |
| Maximálny príkaz horizontálnej rýchlosti [m/s] | 0.5 | 0.5 |

Sú to dve skutočné simulované misie v Gazebo + ArduPilot, nie mock ani
prehratie. Celé čerstvé štarty, senzory a oba okruhy sú v komprimovaných bagoch:
[seed 42](results/mission42/), [seed 73 faults](results/mission73-faults/).
Súbory `subscriptions.json` sú živý odpočet ROS grafu počas prvej rovnej časti.
Dokazujú len povolené vstupy do estimatora a controlleru; dopĺňajú kontrolu zdrojov.

Živé služby pri seede 73:

- GPS OFF 42.035 s → ON 57.036 s, trvanie 15.001 sim s.
- Jednorazový outlier po 60.037 s; log odmietnutia NIS 86.903 > 16.266.
- VO OFF 65.037 s → ON 68.038 s, trvanie 3.001 sim s.
- Žiadny reštart, prechod späť do IDLE ani manuálne riadenie.
- Konečné X/P, pozitívna minimálna vlastná hodnota P a jediný odmietnutý GPS.

Prvý filter mal pri VO výpadku väčšiu procesnú neistotu: najväčší krok polohy
0.478 m a dočasné stúpanie ku 2.38 m. Let to zvládol, ale výsledok motivoval
ďalšie zníženie náhodného zrýchlenia a explicitné zohľadnenie driftu polohy.
Tieto prvé dôkazy ostávajú zachované a nie sú označené ako meranie neskoršieho kódu.

![Seed 42 flight](results/mission42/flight.png)

![Seed 73 live faults](results/mission73-faults/flight.png)

## Overenie upravených neistôt

Commit `b54edcff9f633e68b5231a6debf382ecb7a8c01c` znižuje qa a pridáva qp
podľa [návrhu](design.md). [Úplný let seed 42 so všetkými poruchami](results/final-mission42-faults/)
skončil DONE/disarmed, 80.020 sim s od vzletu, RMSE 0.253 m, maximálny krok
odhadu 0.226 m, priemerná skutočná výška 1.758 m, maximum 1.962 m.
Návrat má XY chybu 0.227 m voči skutočnému štartu. GPS 15.001 s, VO 3.001 s,
outlier odmietnutý s NIS 43.690 > 16.266. Celý experiment trval 188.95 reálnych
sekúnd vrátane predletového čakania a ukončovania.

Vo vývojových záznamoch bol po DONE pri ukončovaní viditeľný KeyboardInterrupt
estimatora: experiment posielal SIGINT celej skupine a `ros2 launch` ho poslal
deťom znovu počas cleanup. Úprava signalizuje iba launch proces, ktorý signál
distribuuje raz. Nejde o prerušenie počas letu; oprava je overená vo finálnom GUI behu.

## Neúspešný GUI pokus a zistená príčina

[GUI seed 123, commit 9dcd305](results/gui123-abort/) sa pri 46.967 sim s
bezpečne prerušil a automaticky pristál. Nebol započítaný medzi úspešné misie.
V bagu je odhad bez medzery dlhšej než 0.024 sim s, IMU bez medzery nad 0.014 s,
žiadny neplatný stav ani covariance a stále približne 50 ms oneskorenie odhadu.
MAVROS state však prichádza raz za simulačnú sekundu: jeho maximálna medzera
bola 1.007 sim s. GUI počas tejto časti bežalo približne 0.39× reálnej rýchlosti
a 3 reálne sekundy sa ukázali ako príliš krátky watchdog pre zdravý heartbeat.

Oprava používa na vek MAVROS state simulačný čas jeho prijatia, zatiaľ čo
watchdog bez akéhokoľvek prijatia odhadu ostáva na reálnom čase. Pri skutočnom
zastavení celej pipeline preto controller ďalej môže požiadať LAND. Chybový log
už vypisuje jednotlivé veky, aby sa podobná situácia dala rozlíšiť priamo.
V tomto pokuse sa zároveň potvrdilo čisté ukončenie oboch vlastných uzlov po
oprave duplicitného SIGINT; `process_exit_codes.mission=0`.

## Zostavenie a testy v dvoch ROS distribúciách

Z GitHubu boli stiahnuté čisté checkouty vetvy `assignment2`. Protokoly
[Jazzy](results/build-jazzy/verification.json) a
[Humble](results/build-humble/verification.json) uvádzajú presný commit,
prázdny Git status, verzie, príkazy aj návratové kódy.

| Prostredie | Overené |
|---|---|
| Ubuntu 24.04 / Jazzy / Python 3.12 / NumPy 1.26 | čerstvé zostavenie 3 balíkov so symlink install; 23 testov: 11 vlastný Python, 2 A1 C++, 10 učiteľské senzory |
| Ubuntu 22.04 / Humble / Python 3.10 / NumPy 2.2 | zostavenie oboch vlastných balíkov; 13 testov: 11 vlastný Python, 2 A1 C++ |

Na už existujúcom Humble bol globálny pip pytest 9 nekompatibilný s jeho
`launch_testing` pluginom a setuptools nerozpoznal `tests_require`. Pôvodne
colcon spustil len C++ testy. Správne overenie používa oddelené prostredie
s pytest 7.4.4 a setuptools 68.2.2, bez zmeny globálnych pip závislostí
iných projektov:

```bash
python3 -m venv --system-site-packages "$HOME/lrs_verify_env"
source "$HOME/lrs_verify_env/bin/activate"
python -m pip install pytest==7.4.4 setuptools==68.2.2
source /opt/ros/humble/setup.bash
# Z koreňa vlastného workspace:
python tools/verify_checkout.py --output runs/verification
```

Pri Jazzy: `python3 tools/verify_checkout.py --output runs/verification --sensors --symlink-install`.
Výsledky sú zvlášť pre obidva systémy; plný Gazebo/ArduPilot let je overovaný
na Jazzy. Humble GUI/ros_gz runtime týmto build testom nie je deklarovaný ako overený.

## Prehratie a interpretácia

```bash
mkdir -p runs/unpacked
tar -xzf docs/assignment2/results/mission73-faults/bag.tar.gz -C runs/unpacked
source tools/environment.sh
python3 tools/replay_localization.py runs/unpacked/bag --output runs/replayed
python3 tools/evaluate_estimate.py runs/unpacked/bag runs/replayed
```

Replay používa aktuálny kód: pri zmene parametrov nemusí numericky zopakovať
historický filter. Historický živý odhad je uložený priamo v bagu. `evaluation.json`
meria EKF voči truth, `flight.json` osobitne trasu, výšku, návrat, čas a stav.
Priestorová RMSE zahŕňa celý dostupný odhad vrátane predletovej inicializácie;
výška v tabuľke používa len interval prvej navigácie až vyžiadania LAND.
Pristátie sa meria voči počiatočnej truth výške, preto môže numericky vyjsť −1 mm.

Hlavná hranica je drift VO: polohová kovariancia modelu s ôsmimi stavmi nie je
záruka pokrytia všetkých korelovaných chýb. Výška ~2 m je riadená podľa odhadu,
nie podľa zakázanej presnej výšky. Reálny hardvér, vietor a výpadok všetkých
senzorov nie sú týmito letmi overené. Testované časovanie vo WSL je pomalšie
než reálny čas a fault služby preto používajú `/clock`, nie shell `sleep 15`.
