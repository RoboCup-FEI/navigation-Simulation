# Caster in Isaac Sim

The caster robot with a RoboSense Fairy 3D lidar, in the RoboCup HCC arena, publishing to ROS 2.

## Structure

```
robot_description/            ROS 2 package with the robot
  description/caster.xacro    
  description/meshes/         
  launch/description.launch.py   
isaac/
  import_robot.py             script 1: xacro -> robot USD
  make_lidar_asset.py         script 2: YAML -> lidar USD
  config/robosense_fairy.yaml lidar parameters
  generated/caster/           robot USD     (created by import_robot.py)
  assets/sensors/             lidar USD     (created by make_lidar_asset.py)
  robot/caster.usda           robot + lidar + Action Graphs
  worlds/robocup_arena/       arena model
  worlds/arena_physics.usda   arena in metres + colliders + lights
  scenes/main.usda            final scene: arena + robot
  open_scene.py               helper for run.sh (opens the scene in the GUI)
run.sh                        starts Isaac Sim with the scene
```

## Scripts

- **`isaac/import_robot.py`** turns `caster.xacro` into a URDF and imports it into `isaac/generated/caster/`. Run it after every URDF change.
- **`isaac/make_lidar_asset.py`** reads `isaac/config/robosense_fairy.yaml` and builds the lidar USD (housing, RTX lidar, IMU) in `isaac/assets/sensors/`. Run it after every YAML change.

## Config

`isaac/config/robosense_fairy.yaml` holds the Fairy's datasheet values: 96 channels, 360° × 32° field of view, 10 Hz, 0.1–150 m range, the built-in IMU, and the housing size.

## USD files

| File | Made by |
|---|---|
| `generated/caster/` | `import_robot.py`, don't edit |
| `assets/sensors/robosense_fairy.usda` | `make_lidar_asset.py`, don't edit |
| `robot/caster.usda` | Claude, while debugging|
| `worlds/arena_physics.usda` | Claude, while debugging|
| `scenes/main.usda` | Claude, while debugging|

Claude generated the last three while debugging. You can make the same files with the two scripts and the Isaac Sim GUI: open a new stage, add references to the generated robot and lidar, build the graphs, and save.
 
 **After you kame changes to URDF, you can just run python scripts for regenerating .usd files, there's no need to do anything in the GUI for changes to robot**
## Action Graphs

They live in `robot/caster.usda` under `/caster/Graphs` and are edited in the Action Graph window.

| Graph | What it does |
|---|---|
| `teleop` | drive with W/S/A/D (click into the viewport first) |
| `ros_clock` | publishes `/clock` |
| `ros_tf` | publishes `/tf`|
| `ros_lidar` | publishes `/rslidar_points` (PointCloud2, frame `lidar_link`) |
| `ros_imu` | publishes `/rslidar_imu` (Imu, frame `lidar_link`) |


## Run

```bash
./run.sh            # open the scene, press Play
./run.sh --import   # regenerate the robot from the xacro first
./run.sh --lidar    # regenerate the lidar from the YAML first
```

Check the topics in another terminal:

## Bugs

- robot moves on its own when standing by approximately 1mm/s. The issue is physx.

## To do
- change damping, stifness and maximum Nm according to real robot.
- check weight according to real robot.
