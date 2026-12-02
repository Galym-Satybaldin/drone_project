# Report for you (work done while you were away, 2026-12-02)

Everything is committed and pushed to GitHub (`master`). Isaac Sim was restarted once at the end with the new code.

## What I did, part by part

| Part | Status | Short |
|---|---|---|
| 1. Protections | DONE | Re-ran the protections test: all 10 checks pass, same numbers as before |
| 2. Rename AUTO -> TRANSITION | DONE | Button, mode, panel texts, log column, tests, plot scripts |
| 3. Autonomous missions | DONE | MISSION mode, 2 example missions, panel, 3D route + trail, route check, logs, plots, test |
| 4. Full check | DONE | All test groups re-run (results below). Isaac Sim restarted |
| 5. Docs | DONE | New HANDOFF.md, CLAUDE.md and TEAM.md updated |

### Part 1: protections (hard turn and forced stall, OFF vs ON)

| Test | Protections OFF | Protections ON |
|---|---|---|
| Hard turn (stick full right 25 s) | lost **76.7 m**, bank 88 deg, spiral dive to 33 m/s | lost **0.5 m**, bank max 36 deg, speed 17.6-18.3 m/s |
| Forced stall (stick full back, pusher cut 25 s) | lost **52.5 m**, wing stalled (0.76) | lost **0.0 m**, Q-ASSIST held it for 43.9 s, then back to plane |

Graphs: `logs/protections/hard_turn.png`, `logs/protections/forced_stall.png`.
Plane audit: **36 PASS, 1 WARN, 0 FAIL** (37 checks), the same as before. The WARN is the old "wing drop 21 deg" at the stall.
Hover / transition test: the same numbers as before (PLANE after 57 s at 20.3 m/s, back to HOVER at 160.5 m).

### Part 2: AUTO is now TRANSITION

- The panel button, the mode name, the texts ("TRANSITION: SPEEDING UP ...") and the class (`TransitionController`).
- Log column `auto_phase` is now `transition_phase`.
- Old things still work: `set_mode("AUTO")` means TRANSITION, and `plot_flight.py` still reads old logs with "AUTO".

### Part 3: missions

How to use: choose a mission in the **Mission** drop-down, press **START MISSION**. Details in `HANDOFF.md`.

What it does: VTOL take-off to 40 m -> climb straight up to 175 m (turning the nose to waypoint 1) -> TRANSITION ->
waypoints in plane mode -> back home -> back-transition 130 m before home -> hover to the home point -> VTOL landing.

Results (headless test, start to finish):

| Mission | Time | Waypoints | Landed from home | Cross-track on straight parts (mean / max) | Overshoot after a 90 deg corner | Altitude error | Closest to a roof |
|---|---|---|---|---|---|---|---|
| city_loop (3.3 km loop) | 393 s | 5/5 | 0.03 m | 0.3 m / 4.4 m | 16-20 m | max 0.8 m | 31.6 m above |
| survey_south_east (3 rows) | 300 s | 6/6 | 0.03 m | 0.9 m / 9.1 m | 19-22 m | max 0.8 m | 29.3 m above |
| survey + ABORT after WP 2 | 238 s | 2/6, then home | 0.03 m | 1.2 m / 9.1 m | 12 m | max 0.8 m | 29.3 m above |

All 3 flights: no wing stall, bank max 31 deg (limit 35), Q-ASSIST never needed, every phase seen.
Big turns (135 deg and more, and U-turns) swing wider, 35-59 m: that is the turn circle of the plane (radius about 57 m
at 18 m/s and 30 deg bank), not a tracking error.

- "Straight parts" = after the turn onto a leg has settled and more than 100 m before the next corner.
- Corner overshoot = how far the plane swings past the new line after a turn (to the outside).
- Graphs: `logs/missions/city_loop_mission.png`, `logs/missions/survey_south_east_mission.png`
  (top view with buildings, altitude, cross-track error). Text: `logs/missions/result_*.txt`.

## Decisions I made without you

1. **Branch**: you said "main", but the repo only has `master`, so I worked on `master`.
2. **"friend-work" branch**: it does not exist. I did not touch `scripts/modules/` (your teammate's files in TEAM.md).
3. **Mission mode name**: `MISSION` (not "AUTO"), so old logs where AUTO meant the transition are not confusing.
4. **Old name still works**: `set_mode("AUTO")` = TRANSITION, so old scripts do not break.
5. **Mission altitudes**: 175-190 m (the tallest building is 148.3 m). The start button checks 20 m above / 40 m beside
   every building and prints a WARNING in the Console if the route is too close. It does not refuse to fly.
6. **Navigation**: L1 guidance (like ArduPilot), max 30 deg bank (the 35 deg protection limit stays on top).
   Turn-ahead: the next leg starts before the corner, by the turn radius plus the distance flown while rolling in.
   For U-turns it uses the 90 deg value (otherwise the plane gave up on the waypoint 135 m early and flew a big loop).
7. **Altitude between waypoints** changes smoothly along the leg (like ArduPilot), not as a jump.
8. **Survey mission**: first 4 rows 120 m apart. The plane needs about 115 m for a U-turn, so it swung 54 m wide
   and never got straight. I changed it to 3 rows 400 m long and 250 m apart (x -50..350, y -350..150).
9. **Back-transition** starts 130 m before home (it needs about 75 m to slow down), then hover to the exact home point.
10. **Manual buttons are locked** while a mission flies (the panel says to use ABORT or Stop).
11. **Route drawing** is on the session layer: it is never saved into the scene file.
12. **Tests run at most 2 at a time** (more gives GPU out-of-memory errors). The plane audit runs alone.
13. **Q-ASSIST speed** stays 16 m/s (you said about 15; the stall speed is 15.3 m/s, so 15 would be too late).
14. **HANDOFF.md** did not exist; I created it.
15. **Test limits I chose** (you did not give numbers): straight parts mean < 3 m and max < 10 m; overshoot after a
    normal corner (up to 100 deg) < 30 m; altitude within 5 m; at least 15 m above any roof; land within 3 m of home.
    "Straight part" = after the plane has settled on the new line, and more than 100 m before the next corner.
16. **Isaac Sim closed once before the plane audit** (the audit runs 4 Isaac processes; with the window open the GPU
    ran out of memory last time). I started it again at the very end, so it was restarted only once.
17. **Big per-frame mission logs** (`logs/missions/*_frames.csv`, 4-7 MB each) are not in git; the graphs and result
    files are. Run `test_missions.py` to make them again.
18. **Run time**: the work took longer than 1 hour (about 2 hours): each mission test is a 5-7 minute flight, and I
    re-flew them after fixing real problems (see Part 3 notes below).

### Part 3 problems I found and fixed on the way

- RETURN used the distance to the last waypoint instead of home, so the back-transition started 300 m too early.
- The turn-ahead for U-turns was 135 m: the plane skipped the waypoint and flew a big loop. Now it uses the 90 deg value.
- The turn-ahead now includes the distance flown while the bank builds up (15 deg/s). It made the start of each turn
  better, but the overshoot after a 90 deg corner is still about 20 m (next step: tuning).
- The target altitude jumped at each waypoint (190 -> 180 m); now it changes smoothly along the leg.
- The test read the result after Stop had reset everything (it said "0/0 waypoints"): fixed.

## Please test when you are back

1. `./start.sh`, wait for `[DRONE] Ready.` The panel is a bit taller now (mission controls under PROTECTIONS).
2. Press **TRANSITION**: it should take off and change to plane flight like the old AUTO button.
3. Choose **city_loop**, press **START MISSION**. Check: yellow route, orange waypoint balls, green home, blue trail.
4. Watch the line under the buttons: phase, next waypoint, distance, ETA.
5. During NAV press **ABORT (RETURN HOME)**: it should turn home, back-transition and land on the start point.
6. Fly **survey_south_east** to the end (about 5 min). It must land on the start point.
7. Press PROTECTIONS OFF and try a mission: it still flies, but you lose the protections (just to see).
8. Look at the two mission graphs in `logs/missions/`.

## Suggested next steps

1. Smaller corner overshoot (now about 20 m): tune `l1_period` / `l1_damping` in `CFG["mission"]`, or allow a faster roll
   rate in missions.
2. Warn in START MISSION when two legs make a U-turn tighter than the plane can fly (like the first survey).
3. Mission editor: click in the 3D view to add waypoints, save to `missions/`.
4. Loiter waypoints (circle a point) and a "land at another place" item, like ArduPilot.
5. Wind: missions with a crosswind to see how L1 holds the line.
6. Fix the last plane-audit WARN (wing drop 21 deg at the stall).
