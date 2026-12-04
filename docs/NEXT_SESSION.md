# Next session: to-do list (read this first)

From the checklist in `docs/REPORT_2026-12-04.md`, updated after the merge of 4 December 2026.

1. Run the long tests on master (missions, plane audit, protections, all brake tests) and report; the merge is already done (ec8ae8c).
2. On master (it has everything): `./start.sh`
   - [ ] SENSOR HORN window: press SENSORS ON. FPS line stays green (30+).
   - [ ] Fly HOVER -> TRANSITION -> PLANE -> HOVER with the sensors ON. It should feel like before.
   - [ ] RViz: `source /opt/ros/jazzy/setup.bash && rviz2 -d rviz/vtol_horn.rviz` shows the lidar points.
3. `MAP=zal2 ./start.sh`
   - [ ] The drone hangs in the scanned hall. Press Play: it holds still.
   - [ ] SENSORS ON: RViz shows the walls of the hall.
   - [ ] Very small joystick moves only (wing tips 13 cm from things).
4. Lidar brake (city or zal2):
   - [ ] LIDAR BRAKE ON, fly towards a building in HOVER: it slows down and stops about 3 m before it.
   - [ ] LIDAR BRAKE OFF: it does not stop.
5. Decide: Q-ASSIST at 16.4 m/s with the horn?
