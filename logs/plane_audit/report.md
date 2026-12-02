# Plane-mode realism audit (CUAV VT240-class, 14.5 kg)

Simulation: Isaac Sim 6.2, drone.py as committed. Protections OFF unless a line says otherwise. Calm air, perfect sensors. VT240 stall at 14.5 kg = 14.5 x sqrt(14.5/13) = 15.3 m/s.

BEFORE (Stage 4.6): 36 PASS, 1 WARN, 0 FAIL. Pictures of the BEFORE graphs: [before/](before/)
**Score: 36 PASS, 1 WARN, 0 FAIL** (out of 37 checks)

| test | check | BEFORE (Stage 4.6) | AFTER | expected | verdict before -> after | in plain words |
|---|---|---|---|---|---|---|
| 1 Trim | elevator at 18 m/s cruise | -0.6 deg | -0.6 deg | about 0 (within +-3) | PASS -> **PASS** | Near cruise the tail needs almost no elevator, like a well-rigged real plane. |
| 1 Trim | elevator range 16-30 m/s | -2.1 .. +2.1 deg | -2.1 .. +2.1 deg | small, within +-6 | PASS -> **PASS** | Across the whole speed range the elevator stays small. |
| 1 Trim | angle of attack vs speed | 8.9 / 6.0 / 2.3 / 0.2 / -1.1 deg | 8.9 / 6.0 / 2.3 / 0.2 / -1.1 deg | falls as speed rises | PASS -> **PASS** | Slower flight needs a higher nose angle, as it should. |
| 1 Trim | throttle 16 / 18 / 30 m/s | 63 / 66 / 100 % | 63 / 66 / 100 % | cruise 50-70 %, 30 m/s near 100 % | PASS -> **PASS** | Cruise uses about two thirds throttle and top speed needs (almost) full throttle. |
| 1 Trim | flown vs calculated trim (alpha) | max diff 0.00 deg | max diff 0.00 deg | < 0.5 deg | PASS -> **PASS** | The flying simulation agrees with the drone's own balance calculation. |
| 2 L/D | max lift/drag | 11.8 at 18.5 m/s | 11.8 at 18.5 m/s | 10-15, near 18 m/s | PASS -> **PASS** | The plane is about as efficient as real small VTOL planes, and most efficient near 18 m/s. |
| 2 L/D | lift/drag at 30 m/s | 7.8 | 7.8 | much lower than max (5-9) | PASS -> **PASS** | Flying fast costs a lot more power, as in reality. |
| 3 Climb | max climb rate at 18 m/s, full throttle | 3.3 m/s (pitch 16 deg) | 3.3 m/s (pitch 16 deg) | 2-6 m/s for this class; physics 3.3 | PASS -> **PASS** | Extra thrust lifts the plane at the rate that energy says it should. |
| 3 Glide | power-off glide at 18 m/s | sink 1.70 m/s, glide ratio 10.6 | sink 1.70 m/s, glide ratio 10.6 | glide ratio ~ L/D (11.8), 8-14 | PASS -> **PASS** | Without power the plane glides about 12 m forward for every metre it drops; but the stopped pusher adds no drag in the model. |
| 4 Stall | stall speed (slowing 1 m/s/s, wings level) | 1-g stall 15.0 m/s (max lift at 14.7 m/s, load 0.95 g, wing CL 1.49) | 1-g stall 15.0 m/s (max lift at 14.7 m/s, load 0.95 g, wing CL 1.49) | ~15.3 m/s | PASS -> **PASS** | The wing stops lifting at the speed the real VT240 does. |
| 4 Stall | what the nose does at the stall | pitch change -3.3 deg in 1 s | pitch change -3.4 deg in 1 s | nose drops by itself (a few deg) | PASS -> **PASS** | A real plane drops its nose at the stall; here it does. |
| 4 Stall | wing drop at the stall (autopilot still holding wings level) | 21 deg | 21 deg | < 20 deg for a docile trainer-like wing; > 60 deg = violent | WARN -> **WARN** | One wing stalls first and the plane rolls hard; the autopilot's aileron on that wing makes it worse. |
| 4 Stall | height lost in recovery (by hand: stick forward, full power) | 12.9 m | 12.9 m | 5-30 m | PASS -> **PASS** | Recovering from a stall costs some height, like in a real plane. |
| 4 Stall | same slow-down with stall protection ON | min speed 14.5 m/s, max stall 0.12, height -31.2 m | min speed 7.3 m/s, max stall 0.03, height -0.3 m | no stall (< 0.3) | PASS -> **PASS** | With protection on, the autopilot does not let the wing stall. |
| 5 Turns | 15 deg bank at 18 m/s: radius / turn rate | 125 m / 8.3 deg/s (bank 15, 18.0 m/s) | 125 m / 8.3 deg/s (bank 15, 18.0 m/s) | theory 123 m / 8.4 deg/s | PASS -> **PASS** | The turn is exactly as tight as the textbook formula says for that bank and speed. |
| 5 Turns | 15 deg bank: height kept | worst 0.1 m, throttle 67 % | worst 0.1 m, throttle 67 % | < 5 m | PASS -> **PASS** | The autopilot holds height in the turn by pulling a bit more and adding power. |
| 5 Turns | 15 deg bank: sideslip while rolling in | max 2.0 deg, rudder at full stop 0.0 s | max 2.0 deg, rudder at full stop 0.0 s | < 3 deg (coordinated), rudder not slamming | PASS -> **PASS** | When it rolls into a turn the nose should follow smoothly; a big sideways skid means poor coordination. |
| 5 Turns | 30 deg bank at 18 m/s: radius / turn rate | 58 m / 17.8 deg/s (bank 30, 18.0 m/s) | 58 m / 17.8 deg/s (bank 30, 18.0 m/s) | theory 57 m / 18.0 deg/s | PASS -> **PASS** | The turn is exactly as tight as the textbook formula says for that bank and speed. |
| 5 Turns | 30 deg bank: height kept | worst 0.6 m, throttle 69 % | worst 0.6 m, throttle 69 % | < 5 m | PASS -> **PASS** | The autopilot holds height in the turn by pulling a bit more and adding power. |
| 5 Turns | 30 deg bank: sideslip while rolling in | max 2.8 deg, rudder at full stop 0.0 s | max 2.8 deg, rudder at full stop 0.0 s | < 3 deg (coordinated), rudder not slamming | PASS -> **PASS** | When it rolls into a turn the nose should follow smoothly; a big sideways skid means poor coordination. |
| 5 Turns | 45 deg bank at 22 m/s: radius / turn rate | 50 m / 25.3 deg/s (bank 45, 22.0 m/s) | 50 m / 25.3 deg/s (bank 45, 22.0 m/s) | theory 49 m / 25.5 deg/s | PASS -> **PASS** | The turn is exactly as tight as the textbook formula says for that bank and speed. |
| 5 Turns | 45 deg bank: height kept | worst 1.1 m, throttle 80 % | worst 1.1 m, throttle 80 % | < 5 m | PASS -> **PASS** | The autopilot holds height in the turn by pulling a bit more and adding power. |
| 5 Turns | 45 deg bank: sideslip while rolling in | max 0.8 deg, rudder at full stop 0.0 s | max 0.8 deg, rudder at full stop 0.0 s | < 3 deg (coordinated), rudder not slamming | PASS -> **PASS** | When it rolls into a turn the nose should follow smoothly; a big sideways skid means poor coordination. |
| 5 Turns | stall in a tightening turn (first wing stall) | at 43 deg bank, 18.0 m/s | at 43 deg bank, 18.0 m/s | 44 deg at that speed (44 deg at 18 m/s) | PASS -> **PASS** | In a steep turn the wing must lift more, so it stalls at a higher speed, at the bank angle theory predicts. |
| 6 Steps | roll step 0 -> 20 deg | rise 1.22 s, overshoot 3 %, settles 1.7 s | rise 1.22 s, overshoot 3 %, settles 1.7 s | rise 0.4-2 s, overshoot < 15 %, settle < 5 s | PASS -> **PASS** | Rolling into a bank is smooth: no instant snap and no wobble. |
| 6 Steps | pitch step +6 deg | rise 1.63 s, overshoot 1 %, settles 1.5 s | rise 1.63 s, overshoot 1 %, settles 1.5 s | rise 0.3-2 s, overshoot < 20 %, settle < 6 s | PASS -> **PASS** | The nose follows the stick smoothly and returns to level flight when released. |
| 6 Steps | yaw (rudder) pulse | max sideslip 2.5 deg, back < 1 deg in 0.7 s | max sideslip 2.5 deg, back < 1 deg in 0.7 s | settles < 5 s, few wobbles | PASS -> **PASS** | After a rudder kick the nose swings back and the side-slip dies out. |
| 7 Modes | short period | gone in 1.07 s | gone in 1.05 s | dies out in ~1-2 s | PASS -> **PASS** | A quick nose bob after a bump fades away in about a second, like a real plane. |
| 7 Modes | phugoid period | 13.1 s | 13.1 s | 8-40 s (simple theory pi*sqrt(2)*V/g = 8 s at 18 m/s; real planes 15-40 s) | PASS -> **PASS** | After a bump the plane slowly swaps speed and height in a long, slow wave. |
| 7 Modes | phugoid damping | damping ratio 0.12 (wave about gone after 17 s) | damping ratio 0.12 (wave about gone after 17 s) | light: 0.02-0.2 (simple theory 0.06) | PASS -> **PASS** | In a real plane this slow wave lasts several cycles; here too. |
| 7 Modes | dutch roll | period 2.6 s, damping ratio 0.18, gone in 2.1 s | period 2.6 s, damping ratio 0.18, gone in 2.1 s | period 1-4 s, damping > 0.08, gone in < 8 s | PASS -> **PASS** | A side-to-side wobble fades away by itself. |
| 7 Modes | spiral (stick fixed, from a 10 deg bank) | bank doubles in 45.6 s (9 -> 18 deg) | bank doubles in 45.3 s (9 -> 18 deg) | stable, or doubles slower than 12-20 s (MIL-F-8785C) | PASS -> **PASS** | Left alone in a small bank the plane slowly tightens the turn, like most real planes. |
| 8 Energy | zoom climb (power off) | 13.1 m (61 % of the no-drag 21.5 m) | 13.1 m (61 % of the no-drag 21.5 m) | about 14.9 m (drag from the polar over the path; pull-up drag makes it a bit less) | PASS -> **PASS** | Trading speed for height works, minus the drag loss a real light plane has. |
| 8 Energy | energy bookkeeping | mismatch 0.6 % (zoom), 0.1 % (glide) | mismatch 0.6 % (zoom), 0.1 % (glide) | < 5 %: no energy appears or vanishes | PASS -> **PASS** | All energy lost is explained by the drag forces: the physics engine does not add or hide energy. |
| 9 Surfaces | each surface moves the plane the right way | aileron+ = roll right, elevator+ = nose down, rudder+ = nose right | aileron+ = roll right, elevator+ = nose down, rudder+ = nose right | all correct at 16-30 m/s | PASS -> **PASS** | Each control surface turns the plane in the correct direction at every speed. |
| 9 Surfaces | surface force vs airspeed | aileron V^2.00, elevator V^2.00, rudder V^2.00 | aileron V^2.00, elevator V^2.00, rudder V^2.00 | ~ V^2 (1.8-2.2) | PASS -> **PASS** | Twice the speed gives four times the control force, like real air. |
| 9 Surfaces | flight response 30 vs 16 m/s | aileron x2.6, elevator x2.9, rudder x3.6 | aileron x2.6, elevator x2.9, rudder x3.6 | ~ (30/16)^2 = 3.5, less with servo lag and damping (2-4) | PASS -> **PASS** | In flight the same stick movement kicks harder at high speed. |

Graphs: [test1_trim.png](test1_trim.png), [test2_lift_drag.png](test2_lift_drag.png), [test3_climb_glide.png](test3_climb_glide.png), [test4_stall.png](test4_stall.png), [test5_turn_stall.png](test5_turn_stall.png), [test5_turns.png](test5_turns.png), [test6_doublets.png](test6_doublets.png), [test7_natural_modes.png](test7_natural_modes.png), [test8_energy.png](test8_energy.png), [test9_surfaces.png](test9_surfaces.png)

## Top 5 most unrealistic things (found in Stage 4.5)

**Stage 4.6: fixes 1-5 are APPLIED.** See the BEFORE vs AFTER table above. Results:
1. Spiral: the bank now doubles in about 26 s (linear model) / 46 s (flight test). Before it was about 4 s. Dutch roll damping is 0.17-0.18.
2. Stall: gradual. The wing drops 21 deg (was 91 deg) and the recovery costs 13 m (was 46 m). The nose drops by itself.
3. Turn entry: sideslip is now under 3 deg (was 7-13 deg). This comes from the aileron-to-rudder mix, the turn-rate rudder, and a bank change of 15 deg/s.
4. Phugoid: damping ratio 0.12 (was 0.24), from a DC-motor pusher model. Top speed is still 30 m/s.
5. Glide: the windmilling pusher and the parked lift props add drag. The glide ratio is 10.6 (was 11.7).

Original findings (kept for the record):

1. **Spiral dive is far too fast (test 7).** With the stick left alone at 10-12 deg bank, the bank doubles in about 4 s and the
   plane dives. In the first audit run a stick-fixed phugoid test slowly rolled to 38 deg and fell 200 m. Real planes of this
   class are spirally neutral, or double the bank in 20 s or more.
   *Likely cause (to check first):* too little "roll back from sideslip" (dihedral effect). The wing has only 1.2 deg of dihedral,
   and the lower fin sits below the centre of mass, which rolls the wrong way when the plane slips.
   *Fix:* measure the roll moment from sideslip (Cl_beta) in the aero model. If it is near zero or the wrong sign, add the
   missing dihedral / wing-fuselage effect (high-wing body effect) as an [E] term in `Aero.compute`. Goal: bank doubling time
   > 20 s in this test.

2. **The stall is too violent (tests 4 and 5).** At the stall, one wing drops by about 90 deg within 1 s and the recovery costs
   about 46 m. In the first audit run, a 45 deg turn at 18 m/s (right at the stall) snap-rolled past 120 deg three times.
   *Cause:* in `Aero.strips`, after the stall the lift jumps from the attached-flow value (CL 1.5) straight to the flat-plate
   value (1.2 sin a cos a, about 0.3 at 16 deg). The jump happens within about 1.5 deg (`width` 0.026 rad). Real airfoils keep
   CL about 1.0-1.2 for several degrees after the stall.
   *Fix:* a softer post-stall curve. For example, make the blend wider (`width` about 0.06), or use a post-stall model that keeps
   about 70 % of CLmax up to about 20 deg (Viterna-style, plate coefficient about 2). Then check the wing drop is < 20-30 deg and
   the recovery costs 10-30 m.

3. **The plane skids when it rolls into a turn (test 5).** It slips 7-13 deg sideways in the first seconds of every turn, and the
   rudder swings between its stops. A coordinated real aircraft (or ArduPilot with a yaw damper) stays under about 3-5 deg.
   *Cause:* the bank command moves at 60 deg/s and the rudder only reacts AFTER the slip (sideslip gain 0.5, yaw-rate gain
   0.8). There is no rudder movement planned for the roll.
   *Fix (controller):* add an aileron-to-rudder mix (rudder feed-forward from the roll-rate command and g*tan(bank)/V). Slow the
   bank change to about 30-45 deg/s, like ArduPilot's roll-rate limit. Lower the rudder rate gain so it does not hit its stops.

4. **The phugoid dies out too fast (test 7).** The period, 15 s, is fine, but the damping ratio is 0.24: the slow speed/height
   wave is gone after about one cycle. Real light planes show several slow cycles (damping 0.05-0.15).
   *Likely cause:* the pusher thrust falls too steeply with speed: about -2.4 N per m/s at cruise (j0 = 0.72 was tuned only to
   cap the top speed at 30 m/s). A real electric motor is limited by power, so its thrust falls about as T/V (about
   -0.7 N per m/s). Estimate: this alone roughly doubles the phugoid damping.
   *Fix:* model the motor with a power limit (thrust x speed <= P_max) and use a measured propeller CT(J) table (APC 20x10),
   instead of setting j0 to fake the top speed. Then check: top speed still 30 m/s, phugoid damping 0.05-0.15.

5. **Power-off glide is too clean (test 3).** The glide ratio (11.7) equals the clean lift/drag exactly, because with zero
   throttle the pusher gives exactly 0 N (`thrust_at` returns 0 below 1e-4 power, and negative thrust is clipped). A stopped or
   windmilling 20-inch propeller is a real drag source of about 1-2 N at 18 m/s, which would make the glide ratio about 9-10.
   *Fix:* allow negative thrust (windmilling) for J > j0, or add a stopped-propeller drag (CdA about 0.01-0.02 m2 [E]) when the
   motor is off.

### Also noticed (smaller)
- With protection OFF, the autopilot's "angle of attack needed" divides by cos(bank) without any limit. In a steep, slow turn it
  pulls past the stall (first audit run: angle of attack 12.5 deg at 47 deg bank), and pushing the stick forward cannot stop it. Suggested fix:
  limit the bank used there to 60 deg, and always cap the angle at the stall angle (separately from the on/off protection).
- With stall protection ON, the angle of attack rings a little (about +-0.5 deg at about 1.5 Hz) while the plane rides the limit
  (test 4 graph). A small gain reduction or a filter would fix it.
- The audit flies in calm air with perfect sensors. Real flights have gusts and sensor noise; adding wind/turbulence is the next
  big realism step after the five fixes above.

