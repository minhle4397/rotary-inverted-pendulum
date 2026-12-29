#!/usr/bin/env bash
# Rotary inverted pendulum in Gazebo: firmware-in-the-loop with a live dashboard.
#
#   gazebo/run.sh                 build the plugin, open Gazebo (left) + dashboard (right), run
#   gazebo/run.sh --paused        same, but wait for Run (dashboard) or play (Gazebo)
#   gazebo/run.sh --no-dashboard  Gazebo only
#   gazebo/run.sh --check         headless 8 s run compared with the SIL plant (PASS/FAIL)
#   gazebo/run.sh --lang en --window 30   options passed to the dashboard
#
# Needs Gazebo Harmonic (gz-sim 8) and its Python bindings; works with the ROS 2 Jazzy vendor
# packages (source /opt/ros/jazzy/setup.bash) or the system gz-harmonic packages.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD="$ROOT/build/gazebo"
WORLD="$ROOT/gazebo/worlds/rotary_pendulum.sdf"
PY="${RIP_PYTHON:-/usr/bin/python3}"   # needs gz.transport13: not the repo .venv

autoplay=1 dashboard=1 check=0 dash_args=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --paused) autoplay=0 ;;
        --no-dashboard) dashboard=0 ;;
        --check) check=1 ;;
        --lang | --window) dash_args+=("$1" "$2"); shift ;;
        -h | --help) sed -n '2,12p' "$0"; exit 0 ;;
        *) echo "unknown option: $1 (see --help)" >&2; exit 2 ;;
    esac
    shift
done

command -v gz >/dev/null || { echo "gz not found: install Gazebo Harmonic or source /opt/ros/jazzy/setup.bash" >&2; exit 1; }

# ---- build the firmware plugin (incremental)
cmake -S "$ROOT/gazebo" -B "$BUILD" >/dev/null
cmake --build "$BUILD" -j"$(nproc)" | grep -vE '^\[ *[0-9]+%\] (Building|Linking)' || true
[[ -f "$BUILD/libRipFirmwareSystem.so" ]] || { echo "plugin build failed" >&2; exit 1; }

export GZ_SIM_SYSTEM_PLUGIN_PATH="$BUILD${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_SIM_RESOURCE_PATH="$ROOT/gazebo/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

# ---- headless comparison with the SIL plant
if [[ $check -eq 1 ]]; then
    exec "$ROOT/.venv/bin/python" "$ROOT/gazebo/check_vs_sil.py"
fi

# ---- windows side by side: Gazebo on the left, dashboard on the right
if [[ "${XDG_SESSION_TYPE:-}" == wayland && -z "${QT_QPA_PLATFORM:-}" ]]; then
    export QT_QPA_PLATFORM=xcb   # Gazebo's ogre2 needs GLX; XWayland also honours window positions
fi
# usable desktop area (without panels): _NET_WORKAREA = x, y, width, height
read -r WX WY WW WA < <(xprop -root _NET_WORKAREA 2>/dev/null | sed -nE 's/.*= *([0-9]+), *([0-9]+), *([0-9]+), *([0-9]+).*/\1 \2 \3 \4/p') || true
WX=${WX:-0} WY=${WY:-0} WW=${WW:-1920} WA=${WA:-1040}
GW=$((WW * 52 / 100)) WH=$((WA - 45))   # 45 px: title bar
DW=$((WW - GW))
sed -E -e "s#<width>[0-9]+</width>#<width>$GW</width>#" -e "s#<height>[0-9]+</height>#<height>$WH</height>#" \
    -e "s#<position_x>[0-9]+</position_x>#<position_x>$WX</position_x>#" \
    -e "s#<position_y>[0-9]+</position_y>#<position_y>$WY</position_y>#" "$ROOT/gazebo/gui.config" >"$BUILD/gui.config"

if [[ $dashboard -eq 1 ]] && ! "$PY" -c "import gz.transport13, gz.msgs10, matplotlib" 2>/dev/null; then
    echo "dashboard needs gz.transport13, gz.msgs10 and matplotlib for $PY" >&2
    echo "(source /opt/ros/jazzy/setup.bash, or set RIP_PYTHON to a python that has them)" >&2
    exit 1
fi

gz sim --gui-config "$BUILD/gui.config" "$WORLD" &
GZ_PID=$!
DASH_PID=""
cleanup() {
    [[ -n "$DASH_PID" ]] && kill "$DASH_PID" 2>/dev/null || true
    kill -INT "$GZ_PID" 2>/dev/null || true   # gz stops its server and GUI
    wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

if [[ $dashboard -eq 1 ]]; then
    play=()
    [[ $autoplay -eq 1 ]] && play=(--autoplay)
    # initial place on the right; --beside-gazebo then snaps to where the WM really put Gazebo
    "$PY" "$ROOT/gazebo/rip_dashboard.py" --geometry "${DW}x${WH}+$((WX + GW))+$WY" --beside-gazebo \
        "${play[@]}" "${dash_args[@]}" &
    DASH_PID=$!
    wait -n "$GZ_PID" "$DASH_PID" || true   # closing either window ends both
else
    wait "$GZ_PID" || true
fi
