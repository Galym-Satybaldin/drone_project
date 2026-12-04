#!/bin/bash
# Runs the flight tests three times: no horn, horn with sensors OFF, horn with sensors ON (HORN env, see horn_test_hook.py).
# Two Isaac Sim processes at most at the same time (GPU memory); the plane audit (4 processes) runs alone at the end.
# Every result is copied into logs/sensor_horn/flight_tests/<test>_<mode>/.
# Usage: scripts/run_horn_flight_tests.sh [lanes|audit|all]     (default all)
source "$(dirname "$(readlink -f "$0")")/config.sh"
cd "$PROJECT_ROOT" || exit 1
PY="$ISAAC_SIM/bin/python3"
R="$LOGS/sensor_horn/flight_tests"
mkdir -p "$R"
WHAT="${1:-all}"

run() {   # run TEST MODE DOMAIN: one test in one mode, then copy its results
    local test="$1" mode="$2" dom="$3" d="$R/${1}_${2}" env_mode="$2"
    [ "$mode" = "none" ] && env_mode=""
    rm -rf "$d"; mkdir -p "$d"
    local t0=$(date +%s)
    case "$test" in
        stage4)      HORN="$env_mode" ROS_DOMAIN_ID=$dom "$PY" scripts/test_stage4.py > "$d/console.log" 2>&1
                     cp "$LOGS/stage4_result.txt" "$d/" ;;
        hover)       HORN="$env_mode" ROS_DOMAIN_ID=$dom "$PY" scripts/test_hover_compare.py "horn_$mode" scripts/drone.py > "$d/console.log" 2>&1
                     mv "$LOGS"/hover_compare/horn_"$mode"_* "$d/" ;;
        protections) HORN="$env_mode" ROS_DOMAIN_ID=$dom "$PY" scripts/test_protections.py > "$d/console.log" 2>&1
                     cp "$LOGS"/protections/{result.txt,hard_turn.png,forced_stall.png} "$d/" ;;
        mission)     HORN="$env_mode" ROS_DOMAIN_ID=$dom "$PY" scripts/test_missions.py city_loop > "$d/console.log" 2>&1
                     cp "$LOGS"/missions/{result_city_loop.txt,city_loop_mission.png} "$d/" ;;
        audit)       HORN="$env_mode" ROS_DOMAIN_ID=$dom AUDIT_OUT="$d" AUDIT_PARALLEL=2 python3 scripts/plane_audit.py > "$d/console.log" 2>&1 ;;
    esac
    echo "$(date +%T) $test $mode done in $(( $(date +%s) - t0 )) s: $(grep -h -m1 -E 'RESULT|PASS.*WARN|ALL PASSED|FAILED' "$d"/*.txt "$d"/report.md 2>/dev/null | head -1)"
}

if [ "$WHAT" = "lanes" ] || [ "$WHAT" = "all" ]; then
    ( for m in none off on; do run stage4 $m 21; done; for m in none off on; do run protections $m 21; done ) &
    ( for m in none off on; do run mission $m 22; done; for m in none off on; do run hover $m 22; done ) &
    wait
fi
if [ "$WHAT" = "audit" ] || [ "$WHAT" = "all" ]; then
    for m in ${AUDIT_MODES:-none off on}; do run audit $m 23; done
fi
echo "ALL RUNS DONE"
