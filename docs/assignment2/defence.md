# Príprava na obhajobu

Najprv spustiť úplnú misiu s iným seedom. Počas letu ukázať
`ros2 node info /localization_estimator` a `/mission_control`: vlastný filter
odoberá iba tri senzory a controller vlastný odhad + MAVROS state.
Výsledky, rovnice a dve schémy sú v [návrhu](design.md) a [overení](validation.md).

| Otázka | Čo vedieť vysvetliť |
|---|---|
| Čo je osem stavov? | ENU xyz, ENU vx/vy/vz, yaw a statický bias gyra. Žiadne integrácie akcelerometra. |
| Prečo je to EKF? | Body rýchlosť závisí od sin/cos odhadovaného yaw. Jacobian zahŕňa aj deriváciu podľa yaw. |
| Ako sa zistí gyro bias? | VO yaw zastaví rast chyby headingu; krížová kovariancia yaw–bias prenesie korekciu aj do biasu. |
| Prečo neberieme VO xyz? | Sú plynulé, ale driftujú; publikovaná malá kovariancia nepredstavuje celú driftovú neistotu. |
| Odkiaľ je dt? | Z rozdielu simulačných značiek meraní, nikdy z frekvencie callbackov alebo wall timeru. |
| Čo robí P? | Rastie v predikcii podľa F a Q, zmenšuje sa opravou; Josephova forma a riešenie systému bez inverzie. |
| Prečo outlier odmietneme? | NIS = rᵀ S⁻¹ r prekročil štatistický prah pre tri polohové zložky; nejde o pevnú vzdialenosť. |
| Čo sa deje bez GPS? | IMU predikcia a VO korekcie pokračujú. GPS po návrate robí bežnú korekciu, bez resetu. |
| Čo sa deje bez VO? | Gyro + pohybový model predikujú, GPS drží polohu, neistota narastie; návrat VO znovu opravuje rýchlosť/yaw. |
| Je yaw presný navždy? | Nie. Drift VO yaw je ďalšia chyba, ktorú model s ôsmimi stavmi úplne neoddelí od gyro biasu. |
| Ako sa lieta na našom odhade? | C++ počíta polohovú chybu z EKF, posiela obmedzenú rýchlosť a yaw rate; MAVROS zabezpečuje transport a autopilot nízke slučky. |
| Prečo 100 GPS vzoriek pred prvým odhadom? | Prvý odhad sa stane nemenným originom. Pri 5 Hz čakáme asi 20 sim s; priemer znižuje štandardnú chybu nezávislého GPS šumu ako 1/√N. Výška ostáva 2 m nad týmto odhadom, bez truth alebo korekcie podľa seedu. |
| Čo znamená RMSE? | Chyba EKF voči truth v samostatnej offline analýze, nie odchýlka MAVROS polohy od setpointu. |

Ukázať zdroje `filter.py` (predikcia, VO Jacobian, Joseph, NIS), `protocol.py`
(povolené polia/rámce), `Fusion` (časová halda) a `initializeLocalization()` /
`localizationTick()` v pôvodnom controlleri A1. Každý parameter má jednotky
a dôsledok: väčšie qa rýchlejšie reaguje, ale pri VO výpadku zvyšuje GPS korekcie;
väčšie R menej verí senzoru; menšia GPS brána odmietne viac meraní.

Malá úprava na požiadanie pred novým štartom:

```bash
ros2 launch lrs_localization mission.launch.py speed:=0.4 tolerance:=0.3
```

Očakávanie: nižšia rýchlosť predĺži let; väčšia tolerancia dovolí skončiť leg
ďalej od rohu. Parametre filtra meniť v samostatnom YAML cez `params_file:=...`.
Pre prvý odhad treba ponechať približne 20 simulačných sekúnd stojaci dron a po dokončení
nevynucovať ďalší vzlet bez nového štartu simulácie a uzlov.

Na odovzdanie použiť posledný overený commit vetvy `assignment2`, nie A1 vetvu.
Učiteľovi na Teams poslať odkaz/hash osobne; automatizácia v tomto riešení
neposiela žiadne správy za študenta.
