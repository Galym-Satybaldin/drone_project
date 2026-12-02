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
