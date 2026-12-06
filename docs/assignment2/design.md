# Návrh riešenia

## Rozhodnutia a hranice riešenia

Používame vlastný EKF v Python/NumPy, nie hotový lokalizačný balík.
Matice majú iba osem stavov a samostatný proces oddeľuje výpočet od C++ riadenia A1.
Alternatívou je Eigen/C++: má menšiu režijnú záťaž, ale matematický prototyp
a replay sa ľahšie kontrolujú v NumPy. Nevýhodou Pythonu je citlivosť na
zbytočné viacvláknové BLAS; pre tieto malé matice nastavujeme jedno vlákno.

VO xyz sa nefúzuje. Charakterizácia ukázala drift približne 1 m za 90 s,
hoci publikovaná kovariancia predstavuje len malý okamžitý šum. Fúzia tejto
polohy ako absolútnej by bola priveľmi sebavedomá. Používame body rýchlosť
a yaw. Výhodou je nižší drift polohy počas krátkeho výpadku GPS; nevýhodou
ostáva pomaly meniaci sa bias rýchlosti a yaw VO. Osem stavov neobsahuje
ďalšie biasy VO a nerieši plnú inerciálnu navigáciu.

Riadenie rozširuje existujúci `mission_node` režimom `mission_type=localization`.
Konštruktor vytvorí iba odbery vlastného odhadu a MAVROS stavu a vráti sa pred
vytvorením starých navigačných odberov A1. Zdieľané ostávajú bezpečnostné
prechody, asynchrónne MAVROS služby a oddelené callback skupiny. Pôvodné
režimy indoor/outdoor si zachovávajú svoj postup aj dokumentáciu.

## Stav, predikcia a kovariancia

Poradie je presne

`X = [px, py, pz, vx, vy, vz, ψ, b]ᵀ`.

Poloha a rýchlosť sú ENU, uhly v radiánoch. Pre časový rozdiel `dt` z hlavičiek:

```text
p⁻ = p + v dt
v⁻ = v
ψ⁻ = wrap(ψ + (ωz − b) dt)
b⁻ = b
P⁻ = F P Fᵀ + Q
F[p,v] = I dt, F[ψ,b] = −dt, ostatná diagonála = 1
```

Gyro je vstup predikcie držaný od posledného dostupného IMU merania (ZOH).
Na každú časovú značku merania najprv predikujeme z predchádzajúceho času;
pri IMU potom uložíme novú hodnotu pre nasledujúci interval.
Rozdiely dlhšie než 0,1 s rozdelíme na menšie kroky bez straty uplynutého času.

Model náhodného zrýchlenia používa pre každú os blok

```text
Q[p,v] = qa [dt³/3  dt²/2; dt²/2  dt] + [qp dt  0; 0  0]
Q[ψ,ψ] = variance(gyro) dt² + qψ dt + qb dt³/3
Q[ψ,b] = Q[b,ψ] = −qb dt²/2
Q[b,b] = qb dt
```

Procesné spektrálne hustoty sú v konfigurácii. Zvyšujú neistotu pri chýbajúcich
meraniach a povoľujú skutočné zrýchlenie pri rozbehu a brzdení. Q nie je rovnaká
konštantná matica pridávaná pri každom callbacku. P sa po každom kroku symetrizuje
a kontroluje na konečné hodnoty a pozitívnu definitnosť Choleského rozkladom.

Po prvých letoch používame `qa=0,01 m²/s³` pre všetky osi: v 0,1 s intervale
dáva rýchlostnú neistotu približne 0,032 m/s. Pôvodných 0,25/0,16 spôsobovalo
veľký nárast P počas straty VO a príliš silné korekcie hlučným GPS. `qp=0,0025
m²/s` pridáva pozičný random walk pre nemodelovaný pomalý drift VO rýchlosti
(5 cm smerodajnej odchýlky v intervale 1 s). V oboch meracích záznamoch sme porovnali
qa 0,25 / 0,04 / 0,01 s rovnakými výpadkami: qa 0,01 zmenšilo maximálny krok
pri VO výpadku z približne 0,60/0,67 na 0,16/0,27 m, pri podobnej celkovej RMSE.
Nie je to doplnkový bias stav ani znalosť skrytej chyby konkrétneho seedu.

## Aktualizácie

GPS: `h(X)=p`, `H=[I 0]`, R je publikovaná 3×3 polohová kovariancia.
GPS orientácia sa vôbec nečíta. Pre rezíduum `r=z−h(X)`:

```text
S = H P⁻ Hᵀ + R
NIS = rᵀ solve(S,r)
K = solve(S, H P⁻)ᵀ
X⁺ = X⁻ + K r
P⁺ = (I−K H) P⁻ (I−K H)ᵀ + K R Kᵀ
```

GPS s NIS nad 16,266236 sa odmietne bez zmeny stavu a P. Ide o 99,9 % kvantil
χ² pre tri zložky, za predpokladu približne gaussovských chýb a primeraného P/R.
Je konfigurovateľný: menší prah zvýši počet falošných odmietnutí, väčší prepustí
väčšie chyby. Matica sa neinvertuje. Ani bežné GPS po výpadku neresetuje stav;
je to štandardná korekcia s aktuálnym P.

VO má `c=cos ψ, s=sin ψ` a skutočný nelineárny model:

```text
hVO(X) = [c vx+s vy, −s vx+c vy, vz, ψ]ᵀ
HVO[:,vx: vz] = [[c,s,0], [−s,c,0], [0,0,1], [0,0,0]]
HVO[0,ψ] = −s vx+c vy
HVO[1,ψ] = −c vx−s vy
HVO[3,ψ] = 1
```

Yaw rezíduum aj opravený yaw sa balia do `[−π,π)`. Jacobian je overený
nezávislými centrálnymi konečnými diferenciami. R pre VO používa publikovanú
kovarianciu s minimálnou varianciou 0,0036 (m/s)² pre rýchlosť a 0,0001 rad²
pre yaw. Tieto konzervatívnejšie podlahy zohľadňujú aj chybu driftujúcej VO,
ale nerobia z korelovaného driftu nezávislý biely šum.

Gyro bias sa stáva pozorovateľným preto, že opakované VO yaw merania
obmedzujú rast yaw, ktorý by spôsobovalo samotné gyro. Člen `F[ψ,b]=−dt`
vytvorí krížovú kovarianciu a yaw inovácia následne opravuje aj b.
Ak VO vypadne, bias sa priamo nekoriguje a neistota yaw rastie. Pri dlhej
nedostupnosti absolútnej orientácie nemožno určiť ľubovoľný gyro a VO yaw-rate
bias samostatne. Odhad b preto obsahuje malú chybu spôsobenú driftom VO yaw;
táto hranica je viditeľná aj na grafoch a nezakrýva sa znalosťou simulátora.

## Inicializácia a časovanie

Pri stojacom drone priemerujeme prvých 100 platných GPS vzoriek, yaw získame
z posledného VO a gyro musí byť dostupné. Pri 5 Hz to trvá približne 20 sim s.
Pre nezávislý GPS Z šum so smerodajnou odchýlkou 0,9 m má priemer 100 vzoriek
štandardnú chybu približne 0,09 m; pri pôvodných 15 vzorkách je to 0,23 m.
Dlhšia inicializácia obmedzuje náhodnú chybu prvého originu, od ktorého sa
odvodzuje aj cieľová výška. Žiadna spawn poloha ani korekcia podľa konkrétneho
seedu sa nekóduje. Nevýhodou je dlhšie čakanie pred prvým odhadom.
Počiatočné P má GPS kovarianciu priemeru plus podlahu 0,04 m², rýchlosť
0,25 (m/s)², yaw 0,01 rad² a bias 0,0025 (rad/s)². Bias začína nulou
s neistotou, nie skrytou hodnotou učiteľského modelu. Počas inicializácie
sa nesmie dron presúvať; tento predpoklad je zámerný.

Tri callbacky nevytvárajú synchronizované trojice. Vkladajú samostatné merania
do časovej haldy, ktorej watermark je najnovšia prijatá značka mínus 50 ms.
Tým vzniká malé oneskorenie, ale bežná odlišnosť poradia callbackov nespôsobí
zahodenie pomalšieho GPS. Pri rovnakej značke spracujeme IMU, VO a GPS;
rovnaká značka rôznych senzorov je platná. Duplikát je rovnaký senzor a značka.
Staršie merania než už spracovaný čas zahadzujeme a počítame, nikdy nepredikujeme
záporným dt. Extrémne oneskorenia nad okno sa neprehrávajú spätne.

Výstup beží približne 50 Hz s časom skutočne spracovaného stavu. GPS/VO výpadok
neblokuje IMU predikciu. Timeout/recovery sa vyhodnocuje raz za simulačnú sekundu
s hranicami GPS 0,7 s, VO 0,3 s, IMU 0,15 s. Odmietnutia GPS sa logujú samostatne.
Pri strate všetkých vstupov sa zastaví výstup a controller po zistení zastarania
požiada LAND; neposkytuje sa vymyslený čerstvý odhad bez nových značiek.
Reštart simulácie vyžaduje reštart uzlov; čas sa nesmie ticho preklopiť a let pokračovať.

## Rámce a riadenie

| Téma | Rámec a použitie |
|---|---|
| `/localization/gps` | `map`: ENU xyz, bez orientácie |
| `/localization/vo` | pose/yaw `vo_odom`, twist `base_link`; body rýchlosť v modeli |
| `/localization/imu` | `base_link`: len omega Z a covariance[8] |
| `/localization/estimate` | pose `map`, twist `base_link`; kovariancie prenesené Jacobianom |
| `/mavros/setpoint_raw/local` | ROS ENU, MAVROS robí NED prevod pre FRAME_LOCAL_NED |
| `/evaluation/ground_truth` | iba oddelené offline vyhodnotenie |

Controller zachytí **prvý platný odhad** ako origin; neskoršie korekcie ho
neposúvajú. Počká 20 simulačných sekúnd pre inicializáciu autopilota, prejde
GUIDED → ARM → TAKEOFF. Zdieľaný CommandTOL požiada vzlet do 2 m. Pri jeho
prijatí zachytíme aktuálny odhad výšky pre potvrdenie stúpania, oddelene od
nemenného prvého mission originu. Rýchlostné riadenie preberá až po najmenej
2 simulačných sekundách, vzostupe o viac než 0,25 m oproti tomuto aktuálnemu
odhadu a kladnej vertikálnej rýchlosti nad 0,08 m/s trvajúcej aspoň 0,2 sim s.
Potvrdenie zostáva zapamätané aj pri následnom brzdení. Tým nemôže samotná
korekcia počiatočnej GPS výšky predčasne nahradiť vzletový príkaz.
Nasleduje presne dvakrát `(0,−4),(2.5,−4),(2.5,0),(0,0)` relatívne ENU
vo výške origin.z + 2 m. A1 indoor transformácia mapy sa tu nepoužíva.

`v_cmd = kp (target−p_est) − kd v_est`, kp=1,2 s⁻¹, kd=0,25.
Horizontálny vektor sa obmedzí na 0,5 m/s, z na ±0,4 m/s. Prílet znamená
3D vzdialenosť pod 0,25 m a odhadnutú rýchlosť pod 0,18 m/s počas 0,3 s
reálneho času. Malá tolerancia a tlmenie brzdia pri rohoch, ale nevyžadujú
nedosiahnuteľnú nulovú chybu pri šume. Alternatívou je posielať priamo polohové
setpointy; pri nich by nízka regulačná slučka mohla sledovať vlastnú lokalizáciu
autopilota namiesto jasného uzavretia polohovej slučky na našom EKF.

Yaw držíme pri pôvodnej odhadnutej hodnote cez wrapped chybu a yaw-rate príkaz,
bez zbytočného otáčania pri každom rohu. Zadanie predpisuje trasu, nie heading.
Geofence je 12 m od originu a 5 m nad ním. Pri stale odhade (>0,5 s simulácie
alebo 3 s bez prijatia odhadu), strate spojenia, stave staršom než 3 simulačné
sekundy, timeout služby alebo fázy sa let preruší. Stav MAVROS má nominálne
1 Hz podľa simulácie; jeho vek preto meriame simulačným časom lokálneho prijatia.
Pôvodný 3-sekundový wall limit pri pomalom GUI nesprávne vyvolal ABORT,
hoci odhad aj senzory prichádzali správne. Wall watchdog 3 s pre chýbajúci
50 Hz odhad zostáva zachovaný.
Po dosiahnutí posledného originu sa vyžiada LAND. DONE vznikne až po
automatickom odzbrojení autopilota; nikdy nevypíname motory podľa hlučnej výšky.
Pri pilotovej zmene režimu sa GUIDED znovu nevynucuje.

## Dátová cesta

```mermaid
flowchart LR
  GPS[GPS ENU xyz + R] --> V[Kontrola rámcov / kovariancie / značky]
  VO[VO body v + yaw] --> V
  IMU[Gyro Z + variance] --> V
  V --> H[Časová halda / 50 ms]
  H --> I[Inicializácia GPS priemer + VO yaw]
  I --> P[CV + gyro predikcia X a P]
  P --> U[GPS NIS brána / VO EKF / Joseph P]
  U --> E[Odometry map a body twist]
  U --> P
  E --> C[Polohová chyba z EKF / obmedzenie v / yaw rate]
  C --> M[MAVROS setpointy]
```

## ROS a procesy

```mermaid
flowchart TB
  G[Gazebo world seed N] --> B[ros_gz_bridge]
  G <--> S[ArduPilot SITL]
  B --> T[Učiteľský sensor_simulator seed N]
  T -->|3 public sensors| E[Python estimator / vlastný proces]
  T -->|evaluation truth| R[rosbag recorder]
  E -->|estimate| C[C++ mission_control]
  E -->|status| R
  E -->|estimate| R
  C -->|velocity + yaw rate| M[MAVROS]
  C -->|async mode / arm / takeoff| M
  M -->|state only| C
  M <--> S
  C --- CG[Telemetry callback group / Control callback group / 3 executor threads]
  T -->|public sensors| R
  R --> O[Offline evaluátor a grafy / žiadny spätný výstup]
```

Estimator nemá spoločný executor s controllerom. C++ krátke callbacky
používajú mutex; náročné plánovanie A1 sa v tomto režime vôbec nespúšťa.
Timer setpointov beží 25 Hz podľa reálneho času aj pri spomalenej simulácii.
Fyzikálne intervaly a fault experiment používajú simulačné sekundy.
