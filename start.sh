#!/bin/bash
# Opens Drone Sim: Isaac Sim 6.2 + the city scene + the drone controls (+ the modules in scripts/autostart.py).
# If it is already open, asks first, then closes it and opens it again.
# Paths come from project.cfg (your own values: project.local.cfg).
# Map:  ./start.sh            -> the city (default)
#       MAP=zal2 ./start.sh   -> the scanned hall zal2 (assets/maps/zal2, hover only: it is small)
# ROS 2: sets up ROS 2 Jazzy itself (also when opened from the desktop icon) and publishes the sensor horn
# topics on ROS_DOMAIN_ID from project.cfg (default 0). RViz with the same domain:  scripts/rviz.sh
source "$(dirname "$(readlink -f "$0")")/scripts/config.sh"
APP="$ISAAC_SIM/bin/isaacsim"
AUTO="$PROJECT_ROOT/scripts/autostart.py"
PAT="^$ISAAC_SIM/bin/python3[.0-9]* $APP --exec $AUTO\$"

if [ ! -x "$APP" ]; then
    msg="Isaac Sim not found: $APP\n\nSet ISAAC_SIM in project.local.cfg (copy project.cfg)."
    zenity --error --title="Drone Sim" --text="$msg" 2>/dev/null || echo -e "$msg"
    exit 1
fi

ros2_setup
echo "Drone Sim: ROS 2 $ROS_DISTRO, ROS_DOMAIN_ID=$ROS_DOMAIN_ID (RViz: scripts/rviz.sh)"
export MAP="${MAP:-city}"
case "$MAP" in city|zal2) ;; *) echo "Unknown MAP=$MAP (use city or zal2)"; exit 1 ;; esac

if pgrep -f "$PAT" > /dev/null; then
    zenity --question --title="Drone Sim" --width=380 --ok-label="Restart" --cancel-label="Cancel" \
        --text="Drone Sim is already open.\n\nRestart it? Unsaved scene changes will be lost.\n\nAfter a crash you can also just press Stop, then Play." || exit 0
    pkill -TERM -f "$PAT"
    for i in $(seq 1 30); do
        pgrep -f "$PAT" > /dev/null || break
        sleep 1
    done
    if pgrep -f "$PAT" > /dev/null; then
        zenity --error --title="Drone Sim" --text="Drone Sim did not close. Close its window, then try again."
        exit 1
    fi
fi
exec "$APP" --exec "$AUTO"
