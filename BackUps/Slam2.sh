#!/bin/bash
# Slam.sh - run Cartographer SLAM + RViz, then save the map when RViz closes.
#
# Changes from the previous version:
#  - No "set -e": with it, a non-zero exit from rviz2 (common when the window
#    is closed or Ctrl-C'd) aborted the script BEFORE the map was saved and
#    BEFORE Cartographer was stopped, leaving it running as an orphan. The
#    next run then started a second copy (the duplicate cartographer_node
#    processes seen earlier).
#  - A trap now always stops Cartographer when the script exits, however it exits.
#  - Refuses to start if Cartographer is already running.
#  - Saves to ~/map (what Nav.sh loads via map:=$HOME/map.yaml). It used to
#    save ~/my_map, so Nav2 never picked up a new map unless you copied it.
#  - The previous ~/map.yaml/.pgm is backed up before being overwritten.
#  - If saving fails, you can retry while Cartographer is still alive instead
#    of losing the map.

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

# --- Launch Cartographer SLAM ---
ros2 launch my_robot_cartographer cartographer.launch.py &
CARTO_PID=$!

sleep 5

# --- Launch RViz (blocks until you close it) ---
if [ -f "$RVIZ_CONFIG" ]; then
  rviz2 -d "$RVIZ_CONFIG"
else
  rviz2
fi

# --- After RViz closes: back up the old map, then save the new one ---
if [ -f "$MAP_PREFIX.yaml" ]; then
  TS="$(date +%Y%m%d_%H%M%S)"
  mkdir -p "$BACKUP_DIR/$TS"
  cp "$MAP_PREFIX".yaml "$MAP_PREFIX".pgm "$BACKUP_DIR/$TS/" 2>/dev/null
  echo "Previous map backed up to $BACKUP_DIR/$TS"
fi

echo "Saving map to $MAP_PREFIX ..."
while ! ros2 run nav2_map_server map_saver_cli -f "$MAP_PREFIX"; do
  read -r -p "Map save failed. Press Enter to retry, or Ctrl-C to quit WITHOUT saving... " _
done

echo "Map saved to: $MAP_PREFIX.yaml  and  $MAP_PREFIX.pgm"
# Cartographer is stopped by the EXIT trap above.
