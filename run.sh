#!/bin/bash
# Spusti Isaac Sim so scenou isaac/scenes/main.usda (arena + caster + lidar Fairy).
#
#   ./run.sh            otvori scenu v GUI
#   ./run.sh --import   najprv pregeneruje robota z xacro (isaac/import_robot.py)
#   ./run.sh --lidar    najprv pregeneruje asset lidaru z yaml (isaac/make_lidar_asset.py)
#
# Isaac Sim publikuje ROS 2 topicy vlastnym bridge (bez sourcnuteho ROS):
# /clock, /tf, /rslidar_points, /rslidar_imu (odometriu dava LIO). Pozriet ich v inom shelli:
#   source /opt/ros/jazzy/setup.bash && ros2 topic list
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ISAACSIM_PATH="${ISAACSIM_PATH:-$HOME/isaacsim}"
SCENE="$ROOT/isaac/scenes/main.usda"

clean_env() {
    env -i HOME="$HOME" USER="${USER:-}" PATH=/usr/bin:/bin TERM="${TERM:-xterm}" \
        DISPLAY="${DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-}" \
        XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" "$@"
}

while [ $# -gt 0 ]; do
    case "$1" in
        --import) clean_env "$ISAACSIM_PATH/python.sh" "$ROOT/isaac/import_robot.py" ;;
        --lidar) clean_env "$ISAACSIM_PATH/python.sh" "$ROOT/isaac/make_lidar_asset.py" ;;
        *) break ;;
    esac
    shift
done

exec clean_env "$ISAACSIM_PATH/isaac-sim.sh" --exec "$ROOT/isaac/open_scene.py $SCENE" "$@"
