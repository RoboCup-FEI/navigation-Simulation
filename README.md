[demo_2026-11-19.webm](https://github.com/user-attachments/assets/999debef-3e80-4632-90cf-dd568baf9424)
# robocup_ws

> Táto vetva je priamym pokračovaním Filipovej vetvy `ros2-jazzy-isaac-sim`.

Simulácia robota MRVK „shoddy“ v Isaac Sim, v aréne RoboCup@Home HCC alebo
v prázdnom svete, s Nav2, lokalizáciou zo Super-LIO, predikciou prekážok,
nasledovaním a sprevádzaním človeka.
ROS 2 Jazzy · Isaac Sim 6.2 · Ubuntu 24.04

## Inštalácia

```bash
git clone <toto repo> ~/robocup_ws && cd ~/robocup_ws
sudo apt install python3-rosdep ros-jazzy-libg2o ros-jazzy-pointcloud-to-laserscan
rosdep update && rosdep install --from-paths src --ignore-src -y --rosdistro jazzy
```

Isaac Sim sa očakáva v `~/isaacsim` (inak `ISAACSIM_PATH`). Workspace sa
zbuilduje pri prvom `./run.sh`.

### Super-LIO (len pre `--lio`)

Samostatný workspace `~/lio_ws` (inak `LIO_WS`). Commit `2544fc1` má rovnaký
algoritmus ako verzia na casterovi (`f89f48d`), mení len build súbory. Do
`~/lio_ws/src` treba aj balík `livox_ros_driver2` (stačia definície správ).

```bash
sudo apt install libgoogle-glog-dev libgflags-dev libtbb-dev
git clone -b ros2 https://github.com/Liansheng-Wang/Super-LIO.git ~/lio_ws/src/Super-LIO
git -C ~/lio_ws/src/Super-LIO checkout 2544fc1
git -C ~/lio_ws/src/Super-LIO apply "$PWD/src/robocup_sim/config/lio/super_lio_robust.patch"   # z koreňa tohto ws
cd ~/lio_ws && source /opt/ros/jazzy/setup.bash && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Patch pridáva parametre `lio.kf.plane_thresh` a `lio.kf.robust_width` (menšia váha
bodov, ktoré nesedia na rovine). Bez neho si Super-LIO postupne nakloní mapu.
Výstup 200 Hz navyše po každom skene dopočíta všetky vzorky IMU (pôvodne ich
preskočil a poloha pri náraze na chvíľu uskočila).
Na jazde A → B → A (30 m) klesla najväčšia chyba z 17 na 3 cm. Šumy IMU v
`config/lio/hesai_sim.yaml` platia pre simulované IMU, na robote ich treba zmeniť.
Robot musí pri štarte pár sekúnd stáť.

## Spustenie

```bash
./run.sh                          # aréna, robot, RViz, ovládanie cez rqt
./run.sh --nav [--planner dwb]    # + Nav2 (predvolene TEB), cieľ cez 2D Goal Pose
./run.sh --nav --slam             # + slam_toolbox (len mapa pre RViz)
./run.sh --lio                    # + Nav2 a SLAM, odometria zo Super-LIO, ciele v map
./run.sh --predictor              # + segmentácia zeme a predictor prekážok
./run.sh --world empty --person "2,-5 12,-5 12,5 2,5" --person-speed 0.8 --follow
./run.sh --lio --follow --person arena --spawn-behind 1.0 --person-speed 0.7
./run.sh --lio --escort --x 8.853 --y -0.187 --yaw 3.133 \
         --escort-goal "3.5,1.2 3.3,3.1 -1.929,2.481,3.008"
./run.sh --model v1 | --headless | --x 2 --y -1 --yaw 1.57 | --build
```

`run.sh` spustí Isaac v čistom prostredí, počká na `/clock` a potom spustí ROS
stranu. ROS ide cez Fast DDS, na prezeranie tém z vlastného terminálu treba
`export RMW_IMPLEMENTATION=rmw_fastrtps_cpp`. Prvé spustenie s `--person`
stiahne postavu z internetu a Isaac potom potrebuje ~2 GB RAM navyše.

`--follow` a `--escort` zapnú aj Nav2 a predictor a dajú sa kombinovať s `--lio`.
**Nasledovanie a sprevádzanie sú zatiaľ beta verzie:** nie sú plne otestované
a nemajú action server, zapínajú sa len pri štarte.
Escort v aréne potrebuje medzibody cez dvere (pozri [Známe obmedzenia](#známe-obmedzenia)).

Posielanie cieľov cez `/navigate_to_pose` z iného programu (napr. pre AI&HMI)
popisuje [docs/navigate_to_pose.md](docs/navigate_to_pose.md).

## Čo beží

- **Isaac** (`src/robocup_sim/isaac`): aréna alebo prázdna podlaha, robot
  model v2 (Hesai XT16, kamera Basler, IMU z Livoxu) na kinematickom podvozku
  riadenom cez `/cmd_vel`. `/odom` je presná svetová póza, rámec `odom` je
  rámec arény (s `--lio` ide presná póza len na `/ground_truth/odom`).
- **Lokalizácia** (`--lio`): `map → odom` slam_toolbox, `odom → base_link`
  Super-LIO z Hesai a IMU (200 Hz). `hesai_lio_points.py` pridá bodom čas
  a kanál, `lio_odom.py` prevedie výstup na `/odom` a TF. Počiatok je štartová
  póza robota v aréne, takže súradnice v `map` sedia s arénou.
- **Chodec** (`--person`): postava z IsaacSim Replicator Agent, ktorá chodí
  dokola po zadaných bodoch po navmeshi.
- **Vnímanie** (`--predictor`): Hesai → `ground_segmentation_ros2` →
  `dynamic_obstacle_predictor` (`src/obstacle_predictor`). Predictor sleduje
  pohybujúce sa objekty, publikuje ich predikované dráhy a pre každý TF
  `agent_<id>`.
- **Lokálna costmapa**: obstacle layer, `PeopleFilterLayer` zo social_nav2
  (vymaže okolie človeka do 0.45 m, aby ho robot nebral ako stenu) a inflácia.
  `SocialLayer` (sociálna zóna) a `PredictedPathObstacleLayer` sú dočasne
  odstránené z `plugins` (nastavenia ostali), lebo robot sa kvôli nim držal
  ďaleko od človeka a pri nasledovaní nevedel ísť tesne za ním.
- **Nasledovanie** (`--follow`): `person_follower.py` posiela stopu človeka
  priamo lokálnemu plánovaču (`follow_path`) a cez `/speed_limit` prispôsobuje
  rýchlosť. Nastavená medzera od predku robota je 0.5 m pri chôdzi a 0.4 m
  v stoji, v ostrých zákrutách krátko narastie. Vyžaduje prebuildovaný TEB
  (`./run.sh --build`).
- **Sprevádzanie** (`--escort`): `escort.py` vedie človeka do cieľa
  `--escort-goal` (jeden bod alebo viac bodov oddelených medzerou, v `map`
  s `--lio`, inak v `odom`) cez `navigate_to_pose`. Keď človek zaostane
  o viac než 2.5 m alebo ho 3 s nevidí, robot zastane a pokračuje, keď je
  človek bližšie než 1.8 m. Simulovaný chodec ide za robotom
  (`--person-follows-robot`, `--person-pace MIN,MAX` mení jeho tempo).

## Zmeny v tejto vetve

**Filip**
- Port z Humble na Jazzy (TEB, costmap_converter, konfigurácie Nav2
  a slam_toolbox).
- Model robota v2 podľa aktuálneho CADu so simulovaným Hesai, kamerou a IMU;
  pôvodný model ostáva ako `--model v1`.
- Výška kinematického podvozku z URDF, nulové trenie, fyzika na 200 Hz.

**Adam**
- Kinematický podvozok sa zapína pred prvým krokom fyziky a odometria je
  svetová póza, takže scéna sa už nenakláňa ani neotáča.
- Predvolený spawn presunutý na (1, 0); v (0, 0) robot zasahoval do rámu dverí.
- Posuvné dvere majú presnú kolíziu; pôvodný kváder bol o 10 cm hrubší, než
  vidí lidar, a robot sa o ne zasekával.
- `/joint_states` z Isaacu s pečiatkou odometrie, kolesá v RVize už
  nezaostávajú za telom.
- Prázdny svet a animovaný chodec.
- Predictor prekážok a segmentácia zeme skopírované z MRVK workspace,
  napojené na Hesai; predictor publikuje TF `agent_<id>`.
- `PredictedPathObstacleLayer` v lokálnej costmape.
- Vrstvy social_nav2 portované na Jazzy vrátane opráv: starí ľudia sa
  zahadzujú a za človekom neostáva stopa zón (zmena `clearArea` v Jazzy).
- Nasledovanie človeka: ide po stope človeka cez `follow_path` a rýchlosť
  ladí cez `/speed_limit`, medzera 0.4–0.5 m. V aréne s `--lio` 3 z 3 jázd
  z A do B.
- Oprava v TEB: zrušenie limitu rýchlosti vracalo predvolených 0.4 m/s
  namiesto `max_vel_x` z configu.
- Sprevádzanie človeka (`--escort`) ako samostatný node.
- Lokalizácia `--lio`: odometria zo Super-LIO (patch s robustnými váhami
  a integráciou všetkých vzoriek IMU), `map → odom` zo slam_toolboxu, ciele
  v `map`. V aréne chyba polohy do ~6 cm.
- Návod a príklad klienta pre `/navigate_to_pose` v `docs/`.
- slam_toolbox len s `--slam`, lebo do mapy zapisoval prechádzajúcich ľudí
  ako steny.

## Známe obmedzenia

- Bez `--lio` beží navigácia v `odom` a globálna lokalizácia nie je.
- Kolízia chodca je len trigger, robot cez neho prejde.
- Nasledovanie a sprevádzanie sú beta verzie: otestované len na niekoľkých
  jazdách v aréne a bez action servera, takže ich iný program (napr. AI) zatiaľ
  nevie spustiť ani zastaviť.
- Predictor vidí len pohybujúceho sa človeka. Pri dverách ho občas stratí
  alebo zamení so stenou, follower a escort ho potom hľadajú znova.
- S `--lio` je mapa pri štarte prázdna a Nav2 plánuje aj cez miesta, ktoré
  ešte nevidel. Do vzdialeného cieľa môže zájsť do slepej miestnosti; escort
  len s cieľom B v aréne sa tak zasekol, s medzibodmi cez dvere prešiel.
- Isaac občas spadne na chybe GPU `DEVICE_LOST`(klasika)_
