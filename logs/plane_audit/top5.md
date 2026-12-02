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
