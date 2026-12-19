#!/bin/bash
# Spusti celu simulaciu: Isaac Sim (arena + robot) a ROS 2 stranu (popis
# robota, relay lidaru, RViz, ovladanie cez rqt, volitelne Nav2).
#
#   ./run.sh                 pri prvom behu zbuilduje ws, potom spusti vsetko
#   ./run.sh --build         najprv prebuilduje ws
#   ./run.sh --nav           aj Nav2 (ciel cez 2D Goal Pose v RViz)
#   ./run.sh --nav --slam    aj slam_toolbox (len mapa pre RViz, navigacia ho nepouziva)
#   ./run.sh --lio           odometriu pocita Super-LIO (Hesai + IMU), nie Isaac; zapne aj --nav
#                            a SLAM, ciele su v map. Potrebuje zbuildovany ~/lio_ws (LIO_WS).
#                            Da sa pridat k --follow aj --escort
#   ./run.sh --nav --planner dwb    lokalny planner: teb (default) | dwb | tr
#   ./run.sh --model v1      povodny model robota (default v2)
#   ./run.sh --predictor     segmentacia zeme z Hesai + dynamic_obstacle_predictor
#   ./run.sh --follow        robot nasleduje cloveka (zapne aj --nav a --predictor)
#   ./run.sh --headless      ostatne volby idu do Isaac skriptu
#                            (--headless, --x, --y, --yaw, --world SUBOR.usd|empty,
#                             --person "x1,y1 x2,y2", --person-speed M_S)
#   ./run.sh --world empty --person "3,-3 3,3"   prazdny svet a chodec medzi bodmi
#   ./run.sh --follow --person arena --spawn-behind 1.0   robot nasleduje chodca A -> B cez dvere
#   ./run.sh --escort        robot vedie chodca do ciela --escort-goal x,y,yaw (default B v
#                            arene); zapne aj --nav a --predictor, chodec ide za robotom
#                            (--person-follows-robot 1.2, ak nie je zadane inak)
#   ./run.sh --escort --x 8.853 --y -0.187 --yaw 3.133   escort v arene z A do B
#   ./run.sh --escort --world empty --x 0 --y 0 --yaw 0 --escort-goal 6,4,1.57
#   ./run.sh --escort --world empty --x 0 --y 0 --yaw 0 --escort-goal "4,0 4,4 0,4 0,0"
#                            escort po stvorci (body oddelene medzerou, yaw nepovinny)
#   ... --person-pace 0.3,1.2   chodec ide nahodnym tempom 0.3-1.2 m/s, obcas zastane
#
# Obe strany bezia v cistom prostredi len s /opt/ros/$ROS_DISTRO (default
# jazzy) a tymto ws, aby
# sa sem nedostal shell z ineho ws ani nastavenie pre realneho robota
# (RMW_IMPLEMENTATION=rmw_zenoh_cpp ...).
set -euo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ISAACSIM_PATH="${ISAACSIM_PATH:-$HOME/isaacsim}"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
STARTUP_TIMEOUT=600
LIO_WS="${LIO_WS:-$HOME/lio_ws}"

BUILD=0
NAV=false
PREDICTOR=false
FOLLOW=false
ESCORT=false
LIO=false
ESCORT_GOAL=-1.929,2.481,3.008
SLAM=false
PLANNER=teb
MODEL=v2
ISAAC_ARGS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --build) BUILD=1 ;;
        --nav) NAV=true ;;
        --slam) SLAM=true ;;
        --lio) LIO=true; NAV=true; ISAAC_ARGS+=(--lio) ;;
        --predictor) PREDICTOR=true ;;
        --follow) FOLLOW=true; NAV=true; PREDICTOR=true ;;
        --escort) ESCORT=true; NAV=true; PREDICTOR=true ;;
        --escort-goal) ESCORT_GOAL="$2"; shift ;;
        --planner) PLANNER="$2"; shift ;;
        --model) MODEL="$2"; shift ;;
        *) ISAAC_ARGS+=("$1") ;;
    esac
    shift
done
if [ "$ESCORT" = true ] && [[ " ${ISAAC_ARGS[*]} " != *" --person-follows-robot "* ]]; then
    ISAAC_ARGS+=(--person-follows-robot 1.2)
fi

LIO_SETUP=""
if [ "$LIO" = true ]; then
    if [ ! -f "$LIO_WS/install/super_lio/share/super_lio/package.xml" ]; then
        echo "--lio: Super-LIO is not built in $LIO_WS (set LIO_WS)" >&2
        exit 1
    fi
    LIO_SETUP="source '$LIO_WS/install/local_setup.bash' &&"
fi

clean_env() {
    env -i HOME="$HOME" USER="${USER:-}" PATH=/usr/bin:/bin TERM="${TERM:-xterm}" \
        DISPLAY="${DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-}" \
        XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" "$@"
}

ros() {
    clean_env RMW_IMPLEMENTATION=rmw_fastrtps_cpp bash -c \
        "source /opt/ros/$ROS_DISTRO/setup.bash && $LIO_SETUP source '$WS/install/setup.bash' && $1"
}

if [ ! -x "$ISAACSIM_PATH/python.sh" ]; then
    echo "Isaac Sim not found at $ISAACSIM_PATH (set ISAACSIM_PATH)" >&2
    exit 1
fi

if [ "$BUILD" = 1 ] || [ ! -f "$WS/install/setup.bash" ]; then
    echo "[run.sh] building $WS"
    clean_env bash -c "source /opt/ros/$ROS_DISTRO/setup.bash && cd '$WS' && colcon build --symlink-install"
fi

ISAAC_PID=""
LAUNCH_PID=""
cleanup() {
    trap - EXIT INT TERM
    [ -n "$LAUNCH_PID" ] && kill -INT "$LAUNCH_PID" 2>/dev/null || true
    [ -n "$ISAAC_PID" ] && kill -TERM -- "-$ISAAC_PID" 2>/dev/null || true
    wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "[run.sh] starting Isaac Sim"
clean_env ROBOCUP_ROS_DISTRO="$ROS_DISTRO" setsid "$ISAACSIM_PATH/python.sh" "$WS/src/robocup_sim/isaac/robocup_isaac.py" \
    --model "$MODEL" "${ISAAC_ARGS[@]}" &
ISAAC_PID=$!

echo "[run.sh] waiting for /clock from Isaac (first start can take minutes)"
for ((t = 0; t < STARTUP_TIMEOUT; t += 2)); do
    if ! kill -0 "$ISAAC_PID" 2>/dev/null; then
        echo "[run.sh] Isaac Sim exited before it was ready" >&2
        exit 1
    fi
    if ros "timeout 5 ros2 topic list 2>/dev/null" | grep -qx /clock; then
        break
    fi
    sleep 2
done
if ((t >= STARTUP_TIMEOUT)); then
    echo "[run.sh] no /clock after ${STARTUP_TIMEOUT}s" >&2
    exit 1
fi

echo "[run.sh] starting ROS 2 side"
ros "exec ros2 launch robocup_sim robocup.launch.py nav:=$NAV planner:=$PLANNER model:=$MODEL predictor:=$PREDICTOR follow:=$FOLLOW escort:=$ESCORT escort_goal:='$ESCORT_GOAL' slam:=$SLAM lio:=$LIO" &
LAUNCH_PID=$!

wait -n "$ISAAC_PID" "$LAUNCH_PID" || true
