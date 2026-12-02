#!/bin/bash
# Opens Drone Sim: Isaac Sim 6.2 + the city scene + the drone controls.
# If it is already open, asks first, then closes it and opens it again.
APP="/home/aybergen/isaacsim62/bin/isaacsim"
AUTO="/home/aybergen/drone_project/scripts/autostart.py"
PAT="^/home/aybergen/isaacsim62/bin/python3[.0-9]* $APP --exec $AUTO\$"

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
