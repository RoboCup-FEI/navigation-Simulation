#!/bin/bash
# Spusti celu simulaciu: Isaac Sim (arena + robot) a ROS 2 stranu (popis
# robota, relay lidaru, RViz, ovladanie cez rqt, volitelne Nav2).
#
# Predvoleny robot je caster (Filipov podvozok, pohyb fyzikou cez kolesa, lidar Fairy).
# Zatial vie len --nav (TEB), --slam, --lio, --amcl a volby Isaacu bez chodca; zvysok je pre MRVK:
#   ./run.sh --nav --world empty --x 0 --y 0 --yaw 0   caster s Nav2 v prazdnom svete
#   ./run.sh --mrvk ...      robot MRVK (shoddy), vsetky volby nizsie (bez --mrvk len --nav, --slam,
#                            --lio, --amcl, --build a volby Isaacu bez chodca)
#
#   ./run.sh                 pri prvom behu zbuilduje ws, potom spusti vsetko
#   ./run.sh --build         najprv prebuilduje ws
#   ./run.sh --nav           aj Nav2 (ciel cez 2D Goal Pose v RViz)
#   ./run.sh --nav --slam    aj slam_toolbox (len mapa pre RViz, navigacia ho nepouziva)
#   ./run.sh --lio           odometriu pocita Super-LIO (3D lidar + IMU), nie Isaac; zapne aj --nav
#                            a SLAM, ciele su v map. Potrebuje zbuildovany ~/lio_ws (LIO_WS).
#                            Da sa pridat k --follow aj --escort
#   ./run.sh --amcl          ako --lio, ale namiesto SLAMu AMCL v hotovej mape areny
#                            (maps/arena.yaml, vyraba ju isaac/make_arena_map.py); len caster
#   ./run.sh --mrvk --nav --planner dwb    lokalny planner: teb (default) | dwb | tr
#   ./run.sh --mrvk --model v1   povodny model MRVK (default v2)
#   ./run.sh --mrvk --predictor     segmentacia zeme z Hesai + dynamic_obstacle_predictor
#   ./run.sh --mrvk --follow        robot nasleduje cloveka (zapne aj --nav a --predictor)
#   ./run.sh --headless      ostatne volby idu do Isaac skriptu
#                            (--headless, --x, --y, --yaw, --world SUBOR.usd|empty,
#                             --person "x1,y1 x2,y2", --person-speed M_S)
#   ./run.sh --mrvk --world empty --person "3,-3 3,3"   prazdny svet a chodec medzi bodmi
#   ./run.sh --mrvk --follow --person arena --spawn-behind 1.0   robot nasleduje chodca A -> B cez dvere
#   ./run.sh --mrvk --escort        robot vedie chodca do ciela --escort-goal x,y,yaw (default B v
#                            arene); zapne aj --nav a --predictor, chodec ide za robotom
#                            (--person-follows-robot 1.2, ak nie je zadane inak)
#   ./run.sh --mrvk --escort --x 8.853 --y -0.187 --yaw 3.133   escort v arene z A do B
#   ./run.sh --mrvk --escort --world empty --x 0 --y 0 --yaw 0 --escort-goal 6,4,1.57
#   ./run.sh --mrvk --escort --world empty --x 0 --y 0 --yaw 0 --escort-goal "4,0 4,4 0,4 0,0"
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
AMCL=false
# startova poza v map pre AMCL, rovnake predvolene hodnoty ako robocup_isaac.py
START_X=1.0 START_Y=0.0 START_YAW=0.0
WORLD_SET=false
ESCORT_GOAL=-1.929,2.481,3.008
SLAM=false
PLANNER=teb
ROBOT=caster
MODEL=v2
MODEL_SET=false
ISAAC_ARGS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --build) BUILD=1 ;;
        --nav) NAV=true ;;
        --slam) SLAM=true ;;
        --lio) LIO=true; NAV=true; ISAAC_ARGS+=(--lio) ;;
        --amcl) AMCL=true; LIO=true; NAV=true; ISAAC_ARGS+=(--lio) ;;
        --x) START_X="$2"; ISAAC_ARGS+=("$1" "$2"); shift ;;
        --y) START_Y="$2"; ISAAC_ARGS+=("$1" "$2"); shift ;;
        --yaw) START_YAW="$2"; ISAAC_ARGS+=("$1" "$2"); shift ;;
        --x=*) START_X="${1#*=}"; ISAAC_ARGS+=("$1") ;;
        --y=*) START_Y="${1#*=}"; ISAAC_ARGS+=("$1") ;;
        --yaw=*) START_YAW="${1#*=}"; ISAAC_ARGS+=("$1") ;;
        --world|--world=*) WORLD_SET=true; ISAAC_ARGS+=("$1") ;;
        --predictor) PREDICTOR=true ;;
        --follow) FOLLOW=true; NAV=true; PREDICTOR=true ;;
        --escort) ESCORT=true; NAV=true; PREDICTOR=true ;;
        --escort-goal) ESCORT_GOAL="$2"; shift ;;
        --planner) PLANNER="$2"; shift ;;
        --mrvk) ROBOT=mrvk ;;
        --model) MODEL="$2"; MODEL_SET=true; shift ;;
        *) ISAAC_ARGS+=("$1") ;;
    esac
    shift
done
if [ "$ROBOT" = caster ]; then
    caster_bad=()
    [ "$FOLLOW" = true ] && caster_bad+=(--follow)
    [ "$ESCORT" = true ] && caster_bad+=(--escort)
    [ "$PREDICTOR" = true ] && caster_bad+=(--predictor)
    [ "$MODEL_SET" = true ] && caster_bad+=(--model)
    [ "$PLANNER" != teb ] && caster_bad+=("--planner $PLANNER")
    for a in "${ISAAC_ARGS[@]}"; do
        case "$a" in --person*|--spawn-behind) caster_bad+=("$a") ;; esac
    done
    if [ ${#caster_bad[@]} -gt 0 ]; then
        echo "[run.sh] caster does not support yet: ${caster_bad[*]} (use --mrvk)" >&2
        exit 1
    fi
fi
if [ "$ESCORT" = true ] && [[ " ${ISAAC_ARGS[*]} " != *" --person-follows-robot "* ]]; then
    ISAAC_ARGS+=(--person-follows-robot 1.2)
fi

if [ "$AMCL" = true ] && { [ "$ROBOT" != caster ] || [ "$WORLD_SET" = true ]; }; then
    echo "[run.sh] --amcl works only with caster in the default arena (no --mrvk, no --world)" >&2
    exit 1
fi

LIO_SETUP=""
if [ "$LIO" = true ]; then
    if [ ! -f "$LIO_WS/install/super_lio/share/super_lio/package.xml" ]; then
        echo "--lio: Super-LIO is not built in $LIO_WS (set LIO_WS)" >&2
        exit 1
    fi
    LIO_SETUP="source '$LIO_WS/install/local_setup.bash' &&"
fi

# Znacka v prostredi vsetkeho, co tento beh spusti; cleanup podla nej najde aj procesy,
# ktore sa odpojili od terminalu (Isaac cez setsid, ros2 daemon). Ine behy sa ho netykaju.
RUN_ID="$$-$(date +%s%N)"
clean_env() {
    env -i ROBOCUP_RUN="$RUN_ID" HOME="$HOME" USER="${USER:-}" PATH=/usr/bin:/bin TERM="${TERM:-xterm}" \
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
run_pids() {
    grep -lzxsF "ROBOCUP_RUN=$RUN_ID" /proc/[0-9]*/environ 2>/dev/null | cut -d/ -f3 || true
}
# signal_run SIGNAL [VZOR]: signal procesom tohto behu (len tym s VZOR v prikaze)
signal_run() {
    local pid
    for pid in $(run_pids); do
        if [ -z "${2:-}" ] || tr '\0' ' ' 2>/dev/null <"/proc/$pid/cmdline" | grep -q -- "$2"; then
            kill "-$1" "$pid" 2>/dev/null || true
        fi
    done
}
# wait_run SEKUNDY: caka, kym vsetko z tohto behu skonci
wait_run() {
    local t
    for ((t = 0; t < $1 * 5; t++)); do
        [ -z "$(run_pids)" ] && return 0
        sleep 0.2
    done
    return 1
}
cleanup() {
    trap - EXIT
    trap '' INT TERM HUP  # dalsie Ctrl+C neprerusi upratovanie
    echo "[run.sh] stopping Isaac Sim and ROS 2"
    signal_run INT "ros2 launch"
    signal_run TERM robocup_isaac.py
    if ! wait_run 10; then
        signal_run TERM
        wait_run 3 || signal_run KILL
    fi
    wait 2>/dev/null || true
    echo "[run.sh] stopped"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP  # zatvorenie terminalu

echo "[run.sh] starting Isaac Sim"
clean_env ROBOCUP_ROS_DISTRO="$ROS_DISTRO" setsid "$ISAACSIM_PATH/python.sh" "$WS/src/robocup_sim/isaac/robocup_isaac.py" \
    --robot "$ROBOT" --model "$MODEL" "${ISAAC_ARGS[@]}" &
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
ros "exec ros2 launch robocup_sim robocup.launch.py robot:=$ROBOT nav:=$NAV planner:=$PLANNER model:=$MODEL predictor:=$PREDICTOR follow:=$FOLLOW escort:=$ESCORT escort_goal:='$ESCORT_GOAL' slam:=$SLAM lio:=$LIO amcl:=$AMCL start_x:=$START_X start_y:=$START_Y start_yaw:=$START_YAW" &
LAUNCH_PID=$!

wait -n "$ISAAC_PID" "$LAUNCH_PID" || true
