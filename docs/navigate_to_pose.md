# NavigateToPose v simulácii

Návod pre tímy, ktoré posielajú robotu ciele (AI&HMI, Middleman). Simulácia
slúži ako testovací server pre `/navigate_to_pose`.

Simulácia beží s casterom v aréne RoboCup@Home. Starší robot MRVK má rovnaké
rozhranie, spustí sa pridaním `--mrvk`.

## Spustenie

Kód je vo vetve `main` repozitára `RoboCup-FEI/navigation-Simulation`, použite jej
najnovší commit. Vývoj pokračuje vo vetve `sim-navigation`.

```bash
git clone https://github.com/RoboCup-FEI/navigation-Simulation.git ~/robocup_ws
```

Potrebné: Ubuntu 24.04, ROS 2 Jazzy, Isaac Sim 6.2 a zbuildovaný Super-LIO
(inštalácia v [README](../README.md#inštalácia)).

```bash
cd ~/robocup_ws
./run.sh --lio --x 8.853 --y -0.187 --yaw 3.133
```

S `--amcl` namiesto `--lio` pozná Nav2 celú mapu arény od štartu, rozhranie je rovnaké.

Robot štartuje v bode A arény. Akcia je pripravená, keď
`ros2 action list` vypíše `/navigate_to_pose`; pri teste to trvalo asi pol
minúty, pri prvom spustení Isaacu niekoľko minút. **Prvých asi 10 s po štarte
neposielajte ciele**: Super-LIO sa inicializuje, kým robot stojí.

`--headless` spustí Isaac bez okna (menej RAM a GPU), RViz beží ďalej.

## Pripojenie

Simulácia používa Fast DDS a ROS doménu 0. Klient na tom istom počítači:

```bash
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_DOMAIN_ID        # alebo ROS_DOMAIN_ID=0
ros2 action list           # musi obsahovat /navigate_to_pose
```


## Rozhranie

| | |
|---|---|
| Akcia | `/navigate_to_pose` |
| Typ | `nav2_msgs/action/NavigateToPose` |
| Rámec cieľa | `map` |

**Cieľ** (`pose`, typ `geometry_msgs/PoseStamped`):
- `header.frame_id = "map"`
- `header.stamp` nechajte 0: Nav2 vezme najnovšiu polohu robota
- `pose.position.x`, `pose.position.y` v metroch, `z` sa ignoruje
- `pose.orientation` je natočenie v cieli ako kvaternión (`z = sin(yaw/2)`,
  `w = cos(yaw/2)`); natočenie sa pri príchode zatiaľ nekontroluje
- `behavior_tree` nechajte prázdne

**Priebežný stav** (feedback):

| Pole | Význam |
|---|---|
| `current_pose` | aktuálna poloha robota |
| `distance_remaining` | zostávajúca dĺžka cesty [m] |
| `navigation_time` | ako dlho jazda trvá |
| `estimated_time_remaining` | odhad zvyšného času |
| `number_of_recoveries` | koľkokrát sa robot zotavoval zo zaseknutia |

**Výsledok:** stav akcie a `error_code` s `error_msg`.

| Stav | Kedy |
|---|---|
| `SUCCEEDED` | robot je do 0,2 m od cieľa |
| `CANCELED` | klient cieľ zrušil, robot zastane |
| `ABORTED` | cieľ sa nepodarilo dosiahnuť, alebo ho nahradil nový cieľ (pozri nižšie) |

Kódy, ktoré sa môžu objaviť pri `ABORTED`:

| `error_code` | Význam |
|---|---|
| 0 | cieľ nahradil nový cieľ (preempcia) |
| 100–107 | chyba lokálneho riadenia (`FollowPath`), napr. 105 = robot sa nehýbe |
| 200–208 | chyba plánovania (`ComputePathToPose`), napr. 204 = cieľ mimo mapy, 208 = cesta neexistuje |

Celý zoznam kódov je v `/opt/ros/jazzy/share/nav2_msgs/action/FollowPath.action`
a `ComputePathToPose.action`.

## Príklady

### Z terminálu

```bash
# poslat ciel a cakat na vysledok
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 6.2, y: 1.95}, orientation: {w: 1.0}}}}"

# to iste aj s priebeznym stavom
ros2 action send_goal --feedback /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 3.3, y: 3.4}, orientation: {z: 0.707, w: 0.707}}}}"
```

Zrušenie: `Ctrl+C` v termináli, kde beží `send_goal`. Na konci vypíše:

```
Result:
    error_code: 0
error_msg: ''

Goal finished with status: SUCCEEDED
```

### Z Pythonu

[navigate_to_pose_example.py](navigate_to_pose_example.py) pošle cieľ, každú
sekundu vypíše zostávajúcu vzdialenosť a na konci stav:

```bash
python3 docs/navigate_to_pose_example.py 3.3 3.4 1.57                    # x y [yaw v rad]
python3 docs/navigate_to_pose_example.py 3.3 3.4 1.57 --cancel-after 3   # zrusi po 3 s
```

```
ciel prijaty: (3.30, 3.40)
  zostava 3.47 m, zotavenia 0
  ...
  zostava 0.35 m, zotavenia 0
SUCCEEDED error_code=0  po 5.2 s
```

Jadro klienta:

```python
client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
goal = NavigateToPose.Goal()
goal.pose.header.frame_id = 'map'
goal.pose.pose.position.x, goal.pose.pose.position.y = 3.3, 3.4
goal.pose.pose.orientation.w = 1.0
future = client.send_goal_async(goal, feedback_callback=on_feedback)
# po dokonceni future: handle = future.result(), handle.accepted
handle.cancel_goal_async()   # zrusenie
handle.get_result_async()    # po dokonceni: .status a .result.error_code
```

## Body v aréne

Súradnice v `map` sa v simulácii zhodujú so súradnicami arény (robot pri štarte
dostane svoju skutočnú polohu).

| Bod | x | y | yaw [rad] |
|---|---|---|---|
| A, štart | 8.853 | -0.187 | 3.133 |
| B | -1.929 | 2.481 | 3.008 |
| pri vstupe do hornej časti | 6.2 | 1.95 | 2.0 |
| horná miestnosť | 3.3 | 3.4 | 1.5 |
| za prvými dverami | 1.6 | -1.4 | -1.0 |

Caster v testoch prešiel všetky body. Do B vedú posuvné dvere pri (-0,3; 1,87),
ktoré simulácia pri štarte otvorí na 1,61 m.

## Ako sa navigácia správa

Overené v simulácii s `--lio` (príchod, zrušenie, cieľ mimo arény a rýchlosti
s casterom, ostatné s MRVK):

- **Príchod:** do 0,2 m od cieľa (cez dvere medzi recepciou a chodbou
  asi 10 s), robot ide najviac 1 m/s.
- **Zrušenie:** `CANCELED` hneď, robot potom do 1 s stojí (čas zastavenia meraný s MRVK).
- **Nový cieľ počas jazdy** nahradí starý. Pôvodný klient dostane `ABORTED`
  s `error_code` 0, nie `CANCELED`.
- **Cieľ mimo arény** (ďalej než asi 15 m od robota): `ABORTED` s kódom 204
  hneď.
- **Pozor, `SUCCEEDED` ďaleko od cieľa:** ak je cieľ v stene, Nav2 ho môže nahradiť
  najbližším voľným bodom do 0,5 m. Caster tak v teste ohlásil `SUCCEEDED` 0,58 m
  od cieľa. Príchod si overte podľa polohy robota v `map`.
- **Cieľ v stene alebo v prekážke:** robot sa ho snaží dosiahnuť, zotavuje sa
  (otočka, čakanie 5 s, cúvnutie) a `ABORTED` príde až po dlhšom čase, v teste
  po 85 s s kódom 100. **Časový limit si strážte sami** a cieľ zrušte.
- **Zaseknutie:** ak sa robot 30 s nepohne aspoň o 0,25 m, lokálne riadenie
  to vzdá a skúša zotavenie; po 6 neúspešných pokusoch `ABORTED`.
  `number_of_recoveries` počíta každý krok zotavenia, preto môže byť vyššie než 6.
- **Fyzické zastavenie** sa samostatne nehlási. Sledujte `/odom`
  (`nav_msgs/Odometry`, 200 Hz v čase simulácie): `twist.twist.linear.x` a
  `angular.z` blízko nuly (v teste do 0,005). Rýchlosti sú merané (Super-LIO), nie príkazy.
- **Prekážky a ľudia:** robot ich obchádza. Človeka, ktorý stojí priamo na
  cieli, nedosiahne a skončí `ABORTED`.


## Známe obmedzenia

- **Prázdna mapa pri štarte (len `--lio`):** Nav2 plánuje aj cez miesta, ktoré ešte nevidel.
  Do vzdialeného cieľa môže najprv zájsť do slepej miestnosti a potom sa vrátiť.
  Pri dlhých presunoch pomáha poslať najprv medzibod (napr. cez body vyššie).
- **Jeden ovládač naraz:** `navigate_to_pose`, follow a escort riadia toho istého
  robota. Kým beží jedno, nespúšťajte druhé.
- **Simulácia beží pomalšie ako reálny čas.** Časy v tomto návode sú namerané
  hodinkami pri simulácii, nastavenia Nav2 (30 s, 5 s) platia v čase simulácie.
