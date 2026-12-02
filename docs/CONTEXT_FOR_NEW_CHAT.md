# Project context: VTOL drone simulation in Isaac Sim (state on 2026-12-02)

Paste this whole file at the start of a new chat. It explains the project, what is done, how we work, and what comes next.

## 1. Who we are and how to help us
- Students working on a dissertation. We are beginners in Isaac Sim.
- We write in English or Russian (often short, with typos). Answer in the language we used, in simple words.
- We like: short numbered steps, ONE command or ONE button instead of many manual steps.
- Always say WHERE to paste something: "Ubuntu terminal" or "Claude Code" or "Isaac Sim -> Window -> Script Editor".
- Most coding is done by **Claude Code** in the terminal. In a chat, the usual job is: explain things, review Claude Code's reports, and write the next message for Claude Code.

## 2. The drone
- Real aircraft: **CUAV Raefly VT240 Pro**, a VTOL quadplane running **ArduPilot QuadPlane**.
  - 4 lift motors (FL, FR, RL, RR) for hover, 1 rear pusher motor for forward flight.
  - Ailerons, elevator, rudder.
- Official specs [SPEC]: wingspan 2.438 m, wing area 0.60 m², cruise 18 m/s, max 30 m/s, stall 14.5 m/s at 13 kg, max takeoff weight 13.5 kg, payload 2 kg, range 310 km, up to 4 h.
- **Our real aircraft weighs 14.5 kg** (measured), about 1 kg over the manual's max takeoff weight. So our stall speed is about 15.3 m/s.
- Battery about 46.6 V in flight (likely 12S).
- Planned payload: a "horn" on top with a **Livox Mid-360 lidar** + **Insta360 360° camera**. It already exists in our robot dog project on GitHub.
- Design finding: in the CAD model, both left props spin the same way and both right props the other way. A real drone needs diagonal props to match (PX4/ArduPilot quad-X), so the two rear props must be swapped on the real drone.

## 3. Setup
- Ubuntu PC, NVIDIA RTX 5080. Isaac Sim Full 6.2.0 (pip install in a venv).
- Start: the **"Drone Sim"** icon, or `~/drone_project/start.sh`. It opens the city scene and loads the controls automatically.
- Project folder: `~/drone_project`. Main code: `scripts/drone.py` (one combined script: physics, controllers, camera, UI, CONFIG at the top).
- GitHub (private): https://github.com/Galym-Satybaldin/drone_project, branch **`master`** (not "main").
- Paths come from `scripts/paths.py` / `project.cfg`. Scene and drone model are in `assets/`.
- Docs in the repo: `CLAUDE.md` (memory for Claude Code), `HANDOFF.md` (full technical handoff), `TEAM.md` (who owns what), `REPORT_FOR_ME.md`, `docs/PROGRESS_2026-12-02.pdf`.

## 4. What is done (all tested, committed, pushed)
| Stage | What it is |
|---|---|
| City + drone | 1 km city with 91 buildings (tallest 148.3 m), asphalt ground; drone imported from Fusion 360 via URDF |
| Controls | Drone Control panel + on-screen joystick; Page Up/Down = altitude, Q/E = yaw; LOCK 3RD PERSON VIEW camera |
| Stage 1-2: hover | Real 4-motor physics. Hover feels like a heavy quadplane: almost level, moves forward with the pusher, max 5 m/s, gentle braking |
| Stage 2: plane | Wing lift/drag, pusher, moving ailerons/elevator/rudder; cruise 18 m/s |
| Stage 3: TRANSITION | Hover -> plane and back (button was called AUTO, now **TRANSITION**); takes about 57 s |
| Logging | Every flight saved as CSV in `logs/` (20 rows/s); `plot_flight.py` makes graphs |
| Realism audit | `plane_audit.py` flies standard flight tests: **36 PASS, 1 WARN, 0 FAIL** (stall 15.0 m/s vs 15.3 expected; turns match theory within 2-3 %) |
| Prop parking | In plane mode the 4 lift props stop lined up with their booms, like the real VT240 |
| Stage 4.7: protections | Bank limit, stall prevention, TECS throttle, **Q-assist**, PROTECTIONS ON/OFF button |
| Stage 4.8: missions | MISSION mode: takeoff -> transition -> waypoints -> return -> land. Examples: `missions/city_loop.json`, `missions/survey_south_east.json`. START MISSION / ABORT buttons |

Key results for the dissertation:
- Protections OFF vs ON: hard turn fell **76.7 m** vs lost **0.5 m**; forced stall fell **52.5 m** vs lost **0 m** (Q-assist caught it).
- Missions: landed **3 cm** from home; on straight legs within **0.3-0.9 m** of the route; altitude within **0.8 m**.
- Every physical value in CONFIG is labelled: [SPEC] manufacturer, [M] measured, [PHYSICS] calculated, [TYPICAL] typical for this aircraft class, [E] estimate.

## 5. Teamwork
- Two people, two Claude Code sessions, one GitHub repo.
- **Me:** `scripts/drone.py` (flight behaviour). **My friend:** new files only, in `scripts/modules/`, on her own branch (not created yet).
- Rule: never both edit `drone.py`.
- Daily routine: start -> "pull the latest master"; end -> "push my work"; finished feature -> pull request -> merge.

## 6. Things we tried and dropped
- NVIDIA's office.usd as a map (indoors, wrong scale).
- A 360 camera + lidar "operator view": too laggy (6 cameras rendering every frame). Switched off; files kept.

## 7. Open questions
1. **What exactly is the dissertation about?** Flight simulation and validation? Sensor/lidar mapping? Air-quality monitoring? This decides the next stages.
2. **Real flight logs from the real VT240** (ArduPilot `.BIN` files from the SD card, or `.tlog` from Mission Planner). My professor wants real telemetry compared with the sim. None found online; ask the lab or CUAV.
3. Our air-quality sensor logs (`ultimate_log_*.csv`, Panfilov / Abylai Khan) were recorded standing still: the flight columns (lat, lon, roll ...) are empty, and some gas values are negative (sensors may need calibration).
4. Real propeller sizes, motors and tail angle are still estimates.

## 8. Next steps (in order)
1. Test the latest version: TRANSITION, START MISSION (city_loop), ABORT, protections OFF vs ON.
2. Friend: the **sensor horn** (Mid-360 + Insta360 from the robot dog repo) as a separate module, light on performance. Note: the Mid-360 sees about 360° x (-7° to +52°) and about 40-70 m, so from 175-190 m mission altitude it will not see the ground; survey missions need a lower altitude.
3. Real log import + replay + REAL vs SIM comparison (ArduPilot autotest logs until real VT240 logs arrive).
4. Wind and sensor noise; a mission editor; fix the last audit WARN (wing drop 21° at the stall).
