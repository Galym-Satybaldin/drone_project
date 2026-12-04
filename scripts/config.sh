#!/bin/bash
# Reads project.cfg (and project.local.cfg) for bash scripts.  Use:  source scripts/config.sh
# After this you have: PROJECT_ROOT, ISAAC_SIM, SCENE, DRONE_DESCRIPTION, DRONE_MODEL, LOGS, BACKUP, SENSOR_DATA
# (all full paths). The Python twin of this file is scripts/paths.py.

PROJECT_ROOT="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)"
export DRONE_PROJECT_ROOT="$PROJECT_ROOT"

_cfg_value() {    # KEY -> value: environment variable, else project.local.cfg, else project.cfg
    local key="$1" v="${!1}" f
    if [ -z "$v" ]; then
        for f in "$PROJECT_ROOT/project.local.cfg" "$PROJECT_ROOT/project.cfg"; do
            [ -f "$f" ] || continue
            v=$(sed -n "s/^[[:space:]]*$key[[:space:]]*=[[:space:]]*//p" "$f" | tail -1 | sed 's/[[:space:]]*$//')
            [ -n "$v" ] && break
        done
    fi
    case "$v" in
        "~") v="$HOME" ;;
        "~/"*) v="$HOME/${v:2}" ;;
        /*) ;;
        *) v="$PROJECT_ROOT/$v" ;;
    esac
    printf '%s' "$v"
}

for _k in ISAAC_SIM SCENE DRONE_DESCRIPTION DRONE_MODEL LOGS BACKUP SENSOR_DATA; do
    printf -v "$_k" '%s' "$(_cfg_value "$_k")"
    export "$_k"
done
unset _k

# ROS_DOMAIN_ID: a number, not a path (environment variable, else project.local.cfg, else project.cfg, else 0)
if [ -z "$ROS_DOMAIN_ID" ]; then
    for _f in "$PROJECT_ROOT/project.local.cfg" "$PROJECT_ROOT/project.cfg"; do
        [ -f "$_f" ] || continue
        ROS_DOMAIN_ID=$(sed -n "s/^[[:space:]]*ROS_DOMAIN_ID[[:space:]]*=[[:space:]]*//p" "$_f" | tail -1 | sed 's/[[:space:]]*$//')
        [ -n "$ROS_DOMAIN_ID" ] && break
    done
    unset _f
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

ros2_setup() {    # ROS 2 Jazzy settings for Isaac Sim and RViz, the same in a terminal and from the desktop icon
    if [ -z "$ROS_DISTRO" ] && [ -f /opt/ros/jazzy/setup.bash ]; then
        source /opt/ros/jazzy/setup.bash          # the system ROS 2 (what your terminal has via ~/.bashrc)
    fi
    if [ -z "$ROS_DISTRO" ]; then                 # no system ROS 2: Isaac Sim's own copy of the ROS 2 libraries
        export ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp
        export LD_LIBRARY_PATH="$LD_LIBRARY_PATH:$ISAAC_SIM/lib/python3.12/site-packages/isaacsim/exts/isaacsim.ros2.core/jazzy/lib"
    fi
}
