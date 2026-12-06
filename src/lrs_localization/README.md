# Lokalizácia dronu – Assignment 2

Vlastný osemstavový EKF v NumPy: `[x,y,z,vx,vy,vz,yaw,gyro_bias]`.
Vstupy sú výhradne `/localization/gps`, `/localization/vo`, `/localization/imu`.
`sensor_monitor` nezávisle kontroluje rámce, kovariancie, značky a frekvencie.
Výstup `/localization/estimate` je `nav_msgs/Odometry`: poloha/yaw v ENU `map`,
lineárny twist v `base_link`. `/localization/filter_status` obsahuje bias,
diagonálu P, NIS, počty odmietnutí a vek senzorov.

| Dokument | Obsah |
|---|---|
| [Návod na samostatné spustenie](../../docs/assignment2/running.md) | Windows/WSL aj Linux, inštalácia, build, normálny let a fault test, ručné terminály, analýza a bežné problémy. |
| [Technický návrh](../../docs/assignment2/design.md) | Rovnice filtra, súradnice a riadenie. |
| [Overenie a výsledky](../../docs/assignment2/validation.md) | Testy, grafy a zaznamenané úspešné misie. |

Nasledujúce sú iba príkazy pre samostatný monitor a estimator, každý vo vlastnom
termináli s načítaným workspace. Úplná misia a jej závislosti sú v návode vyššie.

```bash
colcon build --packages-select lrs_localization
source install/setup.bash
# V jednom termináli:
ros2 run lrs_localization sensor_monitor --ros-args -p use_sim_time:=true
# V druhom termináli s načítaným workspace:
ros2 launch lrs_localization estimator.launch.py
```

Spustiť treba aj učiteľský svet a `localization_sensor_sim` s rovnakým seedom.
Balík neobsahuje kópiu učiteľského simulátora. Merania, záznamy a stav overenia
sú v [dokumentácii](../../docs/assignment2/README.md).

Predikcia používa konštantnú rýchlosť a gyro Z mínus odhadovaný bias.
GPS opravuje xyz so štatistickou bránou. VO opravuje body rýchlosť cez skutočný
nelineárny model a yaw; driftujúca VO xyz sa nefúzuje. Josephova forma aktualizuje P.
Rýchle a pomalé merania sa spracúvajú asynchrónne podľa ich simulačných značiek,
s 50 ms oknom na preskupenie. Neskoré staršie správy a duplikáty sa počítajú a zahodia.
Prvý odhad pri stojacom drone priemeruje 100 GPS vzoriek (približne 20 sim s),
yaw berie z VO, bias začína nulou s neistotou. Dlhší priemer znižuje chybu
prvého odhadu, ktorý controller uloží ako nemenný origin misie. Nastavenia sú
v `config/filter.yaml`.

Replay bez Gazebo/SITL, spúšťaný z koreňa repozitára:

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 tools/replay_localization.py PATH_TO_BAG --output runs/replay
python3 tools/evaluate_estimate.py PATH_TO_BAG runs/replay
colcon test --packages-select lrs_localization
colcon test-result --verbose
```

Replay načítava iba tri senzory. Ground truth číta až samostatný offline evaluator,
ktorý nič nepublikuje. Chyba yaw a biasu obsahuje aj drift VO yaw: osem stavov
nedokáže oddeliť dva ľubovoľné neznáme biasy gyra a VO bez ďalšej informácie.
