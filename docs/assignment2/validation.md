# Overenie a záznamy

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
distribuuje raz. Nejde o prerušenie počas letu; oprava sa overuje v čistom behu.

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
