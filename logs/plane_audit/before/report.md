# Plane-mode realism audit (CUAV VT240-class, 14.5 kg)

Simulation: Isaac Sim 6.2, drone.py as committed. Protections OFF unless a line says otherwise. Calm air, perfect sensors. VT240 stall at 14.5 kg = 14.5 x sqrt(14.5/13) = 15.3 m/s.

**Score: 30 PASS, 3 WARN, 4 FAIL** (out of 37 checks)

| test | check | BEFORE (Stage 4.5) | AFTER | expected | verdict before -> after | in plain words |
|---|---|---|---|---|---|---|
| 1 Trim | elevator at 18 m/s cruise | (new check) | -0.7 deg | about 0 (within +-3) | - -> **PASS** | Near cruise the tail needs almost no elevator, like a well-rigged real plane. |
| 1 Trim | elevator range 16-30 m/s | (new check) | -2.4 .. +2.0 deg | small, within +-6 | - -> **PASS** | Across the whole speed range the elevator stays small. |
| 1 Trim | angle of attack vs speed | (new check) | 9.0 / 6.0 / 2.3 / 0.3 / -1.1 deg | falls as speed rises | - -> **PASS** | Slower flight needs a higher nose angle, as it should. |
| 1 Trim | throttle 16 / 18 / 30 m/s | (new check) | 61 / 65 / 100 % | cruise 50-70 %, 30 m/s near 100 % | - -> **PASS** | Cruise uses about two thirds throttle and top speed needs (almost) full throttle. |
| 1 Trim | flown vs calculated trim (alpha) | (new check) | max diff 0.00 deg | < 0.5 deg | - -> **PASS** | The flying simulation agrees with the drone's own balance calculation. |
| 2 L/D | max lift/drag | (new check) | 11.8 at 18.5 m/s | 10-15, near 18 m/s | - -> **PASS** | The plane is about as efficient as real small VTOL planes, and most efficient near 18 m/s. |
| 2 L/D | lift/drag at 30 m/s | (new check) | 7.8 | much lower than max (5-9) | - -> **PASS** | Flying fast costs a lot more power, as in reality. |
| 3 Climb | max climb rate at 18 m/s, full throttle | (new check) | 5.9 m/s (pitch 24 deg) | 2-6 m/s for this class; physics 5.8 | - -> **PASS** | Extra thrust lifts the plane at the rate that energy says it should. |
| 3 Glide | power-off glide at 18 m/s | (new check) | sink 1.54 m/s, glide ratio 11.7 | glide ratio ~ L/D (11.7), 8-14 | - -> **PASS** | Without power the plane glides about 12 m forward for every metre it drops; but the stopped pusher adds no drag in the model. |
| 4 Stall | stall speed (slowing 1 m/s/s, wings level) | (new check) | 1-g stall 15.0 m/s (max lift at 14.6 m/s, load 0.96 g, wing CL 1.49) | ~15.3 m/s | - -> **PASS** | The wing stops lifting at the speed the real VT240 does. |
| 4 Stall | what the nose does at the stall | (new check) | pitch change -14.5 deg in 1 s | nose drops by itself (a few deg) | - -> **PASS** | A real plane drops its nose at the stall; here it does. |
| 4 Stall | wing drop at the stall (autopilot still holding wings level) | (new check) | 91 deg | < 20 deg for a docile trainer-like wing; > 60 deg = violent | - -> **FAIL** | One wing stalls first and the plane rolls hard; the autopilot's aileron on that wing makes it worse. |
| 4 Stall | height lost in recovery (by hand: stick forward, full power) | (new check) | 46.2 m | 5-30 m | - -> **WARN** | Recovering from a stall costs some height, like in a real plane. |
| 4 Stall | same slow-down with stall protection ON | (new check) | min speed 14.5 m/s, max stall 0.04, height -30.5 m | no stall (< 0.3) | - -> **PASS** | With protection on, the autopilot does not let the wing stall. |
| 5 Turns | 15 deg bank at 18 m/s: radius / turn rate | (new check) | 125 m / 8.2 deg/s (bank 15, 18.0 m/s) | theory 123 m / 8.4 deg/s | - -> **PASS** | The turn is exactly as tight as the textbook formula says for that bank and speed. |
| 5 Turns | 15 deg bank: height kept | (new check) | worst 0.3 m, throttle 66 % | < 5 m | - -> **PASS** | The autopilot holds height in the turn by pulling a bit more and adding power. |
| 5 Turns | 15 deg bank: sideslip while rolling in | (new check) | max 7.0 deg, rudder at full stop 0.0 s | < 3 deg (coordinated), rudder not slamming | - -> **FAIL** | When it rolls into a turn the nose should follow smoothly; a big sideways skid means poor coordination. |
| 5 Turns | 30 deg bank at 18 m/s: radius / turn rate | (new check) | 58 m / 17.8 deg/s (bank 30, 18.0 m/s) | theory 57 m / 18.0 deg/s | - -> **PASS** | The turn is exactly as tight as the textbook formula says for that bank and speed. |
| 5 Turns | 30 deg bank: height kept | (new check) | worst 1.2 m, throttle 67 % | < 5 m | - -> **PASS** | The autopilot holds height in the turn by pulling a bit more and adding power. |
| 5 Turns | 30 deg bank: sideslip while rolling in | (new check) | max 13.2 deg, rudder at full stop 0.3 s | < 3 deg (coordinated), rudder not slamming | - -> **FAIL** | When it rolls into a turn the nose should follow smoothly; a big sideways skid means poor coordination. |
| 5 Turns | 45 deg bank at 22 m/s: radius / turn rate | (new check) | 50 m / 25.2 deg/s (bank 45, 22.0 m/s) | theory 49 m / 25.5 deg/s | - -> **PASS** | The turn is exactly as tight as the textbook formula says for that bank and speed. |
| 5 Turns | 45 deg bank: height kept | (new check) | worst 1.8 m, throttle 78 % | < 5 m | - -> **PASS** | The autopilot holds height in the turn by pulling a bit more and adding power. |
| 5 Turns | 45 deg bank: sideslip while rolling in | (new check) | max 11.7 deg, rudder at full stop 0.0 s | < 3 deg (coordinated), rudder not slamming | - -> **FAIL** | When it rolls into a turn the nose should follow smoothly; a big sideways skid means poor coordination. |
| 5 Turns | stall in a tightening turn (first wing stall) | (new check) | at 44 deg bank, 18.0 m/s | 43 deg at that speed (44 deg at 18 m/s) | - -> **PASS** | In a steep turn the wing must lift more, so it stalls at a higher speed, at the bank angle theory predicts. |
| 6 Steps | roll step 0 -> 20 deg | (new check) | rise 0.72 s, overshoot 5 %, settles 1.0 s | rise 0.4-2 s, overshoot < 15 %, settle < 5 s | - -> **PASS** | Rolling into a bank is smooth: no instant snap and no wobble. |
| 6 Steps | pitch step +6 deg | (new check) | rise 1.28 s, overshoot 5 %, settles 0.9 s | rise 0.3-2 s, overshoot < 20 %, settle < 6 s | - -> **PASS** | The nose follows the stick smoothly and returns to level flight when released. |
| 6 Steps | yaw (rudder) pulse | (new check) | max sideslip 3.6 deg, back < 1 deg in 1.1 s | settles < 5 s, few wobbles | - -> **PASS** | After a rudder kick the nose swings back and the side-slip dies out. |
| 7 Modes | short period | (new check) | gone in 1.00 s | dies out in ~1-2 s | - -> **PASS** | A quick nose bob after a bump fades away in about a second, like a real plane. |
| 7 Modes | phugoid period | (new check) | 15.3 s | 8-40 s (simple theory pi*sqrt(2)*V/g = 8 s at 18 m/s; real planes 15-40 s) | - -> **PASS** | After a bump the plane slowly swaps speed and height in a long, slow wave. |
| 7 Modes | phugoid damping | (new check) | damping ratio 0.24 (wave about gone after 10 s) | light: 0.02-0.2 (simple theory 0.06) | - -> **WARN** | In a real plane this slow wave lasts several cycles; here it dies after about one, too fast. |
| 7 Modes | dutch roll | (new check) | period 3.5 s, damping ratio 0.27, gone in 1.5 s | period 1-4 s, damping > 0.08, gone in < 8 s | - -> **PASS** | A side-to-side wobble fades away by itself. |
| 7 Modes | spiral (stick fixed, from a 10 deg bank) | (new check) | bank doubles in 14.4 s (24 -> 48 deg) | stable, or doubles slower than 12-20 s (MIL-F-8785C) | - -> **WARN** | Left alone in a small bank the plane slowly tightens the turn, like most real planes. |
| 8 Energy | zoom climb (power off) | (new check) | 13.8 m (64 % of the no-drag 21.5 m) | about 14.7 m (drag from the polar over the path; pull-up drag makes it a bit less) | - -> **PASS** | Trading speed for height works, minus the drag loss a real light plane has. |
| 8 Energy | energy bookkeeping | (new check) | mismatch 1.2 % (zoom), 0.1 % (glide) | < 5 %: no energy appears or vanishes | - -> **PASS** | All energy lost is explained by the drag forces: the physics engine does not add or hide energy. |
| 9 Surfaces | each surface moves the plane the right way | (new check) | aileron+ = roll right, elevator+ = nose down, rudder+ = nose right | all correct at 16-30 m/s | - -> **PASS** | Each control surface turns the plane in the correct direction at every speed. |
| 9 Surfaces | surface force vs airspeed | (new check) | aileron V^2.00, elevator V^2.00, rudder V^2.00 | ~ V^2 (1.8-2.2) | - -> **PASS** | Twice the speed gives four times the control force, like real air. |
| 9 Surfaces | flight response 30 vs 16 m/s | (new check) | aileron x2.8, elevator x2.9, rudder x3.5 | ~ (30/16)^2 = 3.5, less with servo lag and damping (2-4) | - -> **PASS** | In flight the same stick movement kicks harder at high speed. |

Graphs: [test1_trim.png](test1_trim.png), [test2_lift_drag.png](test2_lift_drag.png), [test3_climb_glide.png](test3_climb_glide.png), [test4_stall.png](test4_stall.png), [test5_turn_stall.png](test5_turn_stall.png), [test5_turns.png](test5_turns.png), [test6_doublets.png](test6_doublets.png), [test7_natural_modes.png](test7_natural_modes.png), [test8_energy.png](test8_energy.png), [test9_surfaces.png](test9_surfaces.png)

