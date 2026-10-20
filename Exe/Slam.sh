#!/bin/bash
# Slam.sh - run Cartographer SLAM + RViz, then save the map when RViz closes.
#
# How to finish a mapping run: close RViz (window X button, or Ctrl-C in this
# terminal - both are safe). Cartographer keeps running until the map is saved.
#
# Why the process handling below looks careful:
#  - Ctrl-C in a terminal is delivered to EVERY process in the foreground
#    process group. Cartographer used to share that group with RViz, so Ctrl-C
#    killed Cartographer too, and the map was gone before map_saver could read
#    it ("Failed to spin map subscription"). Cartographer now runs in its own
#    process group (set -m), so Ctrl-C only reaches RViz.
#  - trap ':' INT keeps THIS script alive when Ctrl-C closes RViz, so it goes on
#    to save the map instead of aborting.
#  - An EXIT trap always stops Cartographer when the script ends, however it
#    ends, and the script refuses to start if Cartographer is already running
#    (no more duplicate cartographer_node processes).
#  - No "set -e": RViz often exits non-zero when closed, which must not abort
#    the script before the map is saved.
#  - Saves to ~/map (what Nav.sh loads via map:=$HOME/map.yaml). The previous
#    map is backed up to ~/map_backups/<timestamp>/ first.

source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

MAP_PREFIX="$HOME/map"          # keep in sync with map:=$HOME/map.yaml in Nav.sh
BACKUP_DIR="$HOME/map_backups"
RVIZ_CONFIG="$HOME/ros2_ws/src/my_robot_cartographer/rviz/my_robot_cartographer.rviz"

# --- Don't start a second Cartographer ---
if pgrep -f cartographer_node > /dev/null; then
  echo "Cartographer is already running. Stop it first with:  pkill -f cartographer"
  exit 1
fi

# --- Always stop Cartographer when this script exits (normal, Ctrl-C, or error) ---
CARTO_PID=""
cleanup() {
  if [ -n "$CARTO_PID" ] && kill -0 "$CARTO_PID" 2>/dev/null; then
    kill "$CARTO_PID" 2>/dev/null
    wait "$CARTO_PID" 2>/dev/null
  fi
}
trap cleanup EXIT

# Ctrl-C should only close RViz, not abort this script (see header).
trap ':' INT

# --- Launch Cartographer SLAM in its own process group ---
set -m
ros2 launch my_robot_cartographer cartographer.launch.py &
CARTO_PID=$!
set +m

sleep 5

# --- Launch RViz (blocks until you close it) ---
if [ -f "$RVIZ_CONFIG" ]; then
  rviz2 -d "$RVIZ_CONFIG"
else
  rviz2
fi

# From here on, Ctrl-C should really quit (EXIT trap still stops Cartographer).
trap - INT

# --- Can't save a map from a Cartographer that is gone ---
if ! kill -0 "$CARTO_PID" 2>/dev/null; then
  echo "ERROR: Cartographer is no longer running, so the map cannot be saved."
  echo "       It was probably stopped during mapping. Re-run Slam.sh."
  exit 1
fi

# --- Back up the old map, then save the new one ---
if [ -f "$MAP_PREFIX.yaml" ]; then
  TS="$(date +%Y%m%d_%H%M%S)"
  mkdir -p "$BACKUP_DIR/$TS"
  cp "$MAP_PREFIX".yaml "$MAP_PREFIX".pgm "$BACKUP_DIR/$TS/" 2>/dev/null
  echo "Previous map backed up to $BACKUP_DIR/$TS"
fi

echo "Saving map to $MAP_PREFIX ..."
while ! ros2 run nav2_map_server map_saver_cli -f "$MAP_PREFIX"; do
  if ! kill -0 "$CARTO_PID" 2>/dev/null; then
    echo "ERROR: Cartographer stopped while saving - the map is lost. Re-run Slam.sh."
    exit 1
  fi
  read -r -p "Map save failed. Press Enter to retry, or Ctrl-C to quit WITHOUT saving... " _ || exit 1
done

echo "Map saved to: $MAP_PREFIX.yaml  and  $MAP_PREFIX.pgm"
# Cartographer is stopped by the EXIT trap above.
