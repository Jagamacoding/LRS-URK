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
