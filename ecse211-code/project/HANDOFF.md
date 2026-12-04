# ECSE 211 final project: mapping (Phase 1), status as of 2026-12-04

Branch `final-project-mapping`, code in `ecse211-code/project/`.
On the robot the scripts live in `/home/pi/Documents/ecse211-code/labs/` (next to `utils/` and `stop_robot.py`).

## TL;DR
- **The robot was rebuilt (no turret): see "Current robot" at the bottom.** `phase11.py` maps a street from
  the entrance with a right-facing ultrasonic, a front touch sensor and two light sensors on the grid lines. The
  sections in between describe the earlier turret robot.
- **`turret_map.py` maps a street reliably when the robot is placed by hand at the entrance.** Three runs on the
  current winding street gave the same map every time (1.5 left, 1 right, 3 right, 1 left, 1 right, 1 left, ...).
  Problems: it runs out of time (115 s limit) before the end of a long street, and the robot ends up 5-10 cm
  off-centre after turns, so it scrapes walls.
- **`phase1.py` (origin -> entrance -> map -> back to origin) is written but not reliable yet.** Getting from the
  origin into the entrance straight and centred is the weak part (the robot leans right on open floor), and the drive
  back has no position correction and **no stall stop yet** (it once kept pushing into a wall).
- Phase 2 (snow) not started. Pause/resume between phases not started.

## Robot
- Ports: **A = left wheel, D = right wheel** (both mounted flipped, `MOTOR_DIRECTION = -1`), **B = paddle**,
  **C = turret** (ultrasonic on top), **S2 = EV3 ultrasonic**. S1, S3, S4 free (planned: touch sensor as a rear
  bumper / start button on S1; a gyro would help most with heading if the kit has one).
- Body 29 cm long, 19 cm wide. Drive axle 4.5 cm from the rear, 24.5 cm from the nose. Turret pivot 13 cm ahead of
  the axle on the centre line; sensor face ~2-3 cm out from the pivot (measured at every start).
  Wheel radius 2.10 cm (checked: the reading ahead shrinks 1.00 cm per wheel cm), wheel track 11.3 cm.
- In a 30.48 cm street there is only **5.7 cm clearance per side** when centred. The robot can't spin 90 deg in a
  street: the nose sweeps a 26 cm radius. Corners use spin ~50 deg + 3 cm forward + 30 cm radius arc.
- Turret: negative encoder = LEFT. The brick's built-in position control stops 5-7 deg short, so all scripts use
  their own speed control for the turret and the wheels. `set_dps` only takes whole deg/s.

## Running safely
- Start scripts detached so they can be stopped at once:
  `ssh pi@dpm-70.local 'cd /home/pi/Documents/ecse211-code/labs && (setsid nohup python3 turret_map.py > turret_map_out.txt 2>&1 < /dev/null &)'`
- **Stop** (replace the name; the `[t]` stops pkill from matching its own shell):
  `ssh pi@dpm-70.local 'pkill -f "[t]urret_map.py"; cd /home/pi/Documents/ecse211-code/labs && python3 stop_robot.py'`
- Every script stops the motors in a `finally` block (Ctrl+C / pkill / errors).
- After a run, read `<script>_out.txt` and the CSV log (every reading, turret angle commanded + actual).

## Files (`ecse211-code/project/`)
| File | What it is |
|---|---|
| `turret_map.py` | Street mapping from the entrance (robot placed by hand). Prints the map, saves `street_map_turret.json`, logs `turret_map_log.csv`. |
| `phase1.py` | Full Phase 1: `python3 phase1.py s1x s1y s2x s2y d1x d1y d2x d2y` (grid coords). Add `approach` at the end to only drive origin -> entrance and measure (no mapping). Logs `phase1_log.csv`, saves `phase1_map.json`. |
| `turn_calibrate.py` | Motion tests: `wheel`, `spin [deg] [leftfirst]`, `arc`, `straight [speed]`. Same speeds as `turret_map.py`. |
| `turret_aim_check.py` | Turret + sensor only (wheels never move): sweeps the side walls and fans across ahead. `python3 turret_aim_check.py [wall_ahead_cm]`. |
| `turret_test.py` | Turret direction test (done: left = negative). |
| `paddle_drive_test.py` | Paddle: `collect` (drive slowly + paddle in) / `dump` (paddle out). Which spin direction collects is NOT confirmed. |
| `turret_map11.py`, `phase11.py`, `turn_calibrate11.py` | The current robot (see "Current robot" below). |
| `light_read.py`, `line_test.py`, `paddle_d_test.py` | Current robot helpers (see below). |
| `street_map_command.py` | Old design (fixed 45-degree sensor), abandoned. |
| `sim/` | Simulator: `python3 sim/run_sim.py --design turret --script <copy> --only 1 2 3 --seeds 10 --quiet`. It can't model slip, wheel play or collisions; to simulate `turret_map.py` copy it and set `TURRET_LEFT_SIGN = 1`, `SPIN_TRACK = 11.3`, `SPIN_SLIP = 0.0`, and the output name `street_map.json`. Results in `sim/out/` (git-ignored; check timestamps). |

## How `turret_map.py` works
Start position: axle on the entrance line (between s1 and s2), centred, facing into the street, turret straight ahead.
1. Sweep the turret across both side walls (90 +/- 35 deg) -> where "straight ahead" really is (fixes a hand-aimed
   turret) and the sensor face offset.
2. Each straight: drive 20 cm looking ahead -> turret to one side, drive 10 cm reading the wall (heading from the
   change, offset from the distance) -> one forward S-curve back to the centre line, ending parallel.
3. Wall ahead at the stop distance -> look left and right -> open side = turn direction. Spin angle and start point
   come from `SPIN_TABLE` by how far off-centre the robot is; turn = spin + 3 cm + 30 cm radius arc.
4. Both sides open (checked twice) = end of street; the exit is snapped to the grid line between the last wall and
   the first open reading (backs up to check only if two grid lines fit).
5. Stuck check: wheels moved 6 cm but the close reading ahead didn't change -> stop and check.
6. 115 s limit. Distances from wheel encoders, snapped to the 30.48 cm grid.
Key settings: DRIVE 150, SIDE 80, APPROACH 70, BACK 80, TURN 90 deg/s; SPIN_TRACK 12.6 + SPIN_SLIP 1.33 cm (slip only
for spins >= 30 deg); ARC_TRACK 11.3 (never measured); DRIVE_TRIM 0. `END_CHECK` is an optional hook (off unless
`phase1.py` sets it): before accepting an end, sweep the sides; walls found at an angle = robot crooked, not an end.

## How `phase1.py` works
- Start: axle centred on (0,0), facing +y, turret straight ahead. Facing into the street, s1 is on the left (spec).
- Path planner on a half-tile grid: straight legs, 90-deg spins only where the whole spin circle (28 cm) is clear of
  boxes and the map edge, and the corner manoeuvre in one-tile corridors. Before mapping it only knows the two boxes
  beside the entrance; after mapping, wall boxes = all squares around the street except just outside entrance/exit.
- Last stretch into the entrance: the turret looks at the s1-side box and corrects the stop from where the box
  appears (max 8 cm; only readings ~7-19 cm count).
- At the entrance: if more than 8 deg crooked or more than 3 cm off-centre it backs out, fixes it and re-enters (max 2
  fixes). Then maps with `turret_map.py`'s code, keeping track of the grid, prints the map in grid coordinates.
- It does not drive back if the map can't be right (off the grid, crosses itself, a piece under half a tile) or the
  mapping didn't finish.
- Open-floor settings: TRAVEL_SPEED 150 (300 made the robot come out crooked), TRAVEL_TRIM 0.01 (right wheel 1% ahead:
  the robot leans right on open floor), APPROACH_SPIN 86 deg for spins on the way in (90 over-turned there; 82 was
  tried before the trim), 230 s safety limit.

## Test history (real robot, 2026-12-01/02)
- Calibration: wheels/directions OK; straight driving OK in the street after a right-wheel play fix; `spin 90` on open
  floor = exactly 90 deg there and back (tested twice, after the fix). Arc never measured.
- `turret_map.py` on a 3.5 -> right -> 1.5 street: correct map in 72.7 s, no wall contact.
- `turret_map.py` on the current winding street, 3 runs: same map each time, hit the 115 s limit after 5-6 corners,
  touched walls; robot 5-10 cm off-centre at most corner stops, worst right after a turn.
- `phase1.py`, 3 full runs + 2 approach tests on the Figure 1 layout (s1 (1,3), s2 (1,2)):
  - The robot arrived crooked (pointing right) and/or ~5-7 cm right of centre and touched the s2-side box. Causes found:
    300 deg/s legs (fixed: 150), the robot leaning right on the 76 cm leg (TRAVEL_TRIM added, not fully fixed: still
    4.8 deg right in the last run), possibly placement at the origin (the AXLE must be on (0,0), 4.5 cm from the rear).
  - The sideways-shift fix at the entrance made the angle worse (4.8 -> 11.5 deg); 3 entrance tries cost ~90 s.
  - Last full run mapped 3.5 -> right -> 1.5 (exit (4.5,1)), not 4.5 -> right -> 2.5 as the layout was described:
    check the real layout. On the way back it hit a wall and kept pushing until grabbed (no stall stop in open-floor
    driving).
  - The entrance box was seen ~5.5 cm later than expected on every try: the expected beam lag may be wrong.

## Next steps (in order)
1. **Stall stop for open-floor driving in `phase1.py`** (`travel()`): stop and end if the wheels turn much less than
   expected. Must-have before the next full run.
2. **Corner turns that leave the robot centred** (`turret_map.py`): test one corner on its own and see where it ends
   up; measure the arc (`turn_calibrate.py arc`) since the corner and S-curves depend on ARC_TRACK.
3. **Speed** (`turret_map.py`): the winding street needs more than 115 s. Faster straights (150 -> 200 deg/s) and
   quicker corner looks; the whole phase incl. origin travel must fit in 120 s.
4. **Entrance on the first try** (`phase1.py`): replace the sideways-shift fix, finish the trim, check the beam lag.
5. **Position checks on the way back** (use the ultrasonic on known wall boxes) instead of driving blind.
6. Pause between phases + resume on command (touch sensor on S1 or a key press), then Phase 2: paddle direction,
   pickup test with pom-poms (incl. next to walls), drop-off, no wall contact allowed (-2 each).

## Current robot (rebuilt, no turret, 2026-12-04): `phase11.py` + `turret_map11.py`
This is the build being worked on. Everything above about the turret robot is history.

**Hardware**
- Ports: **B = left wheel, D = right wheel** (`MOTOR_DIRECTION = -1`), **C = paddle** (not used in mapping; spins
  fine at 450 deg/s, which direction collects is not confirmed), A empty.
- Sensors: **S1 = left light sensor (EV3 colour)**, **S2 = right light sensor (NXT colour, "RGB")**, both 7 cm ahead
  of the axle pointing down, ~18.5 cm apart; **S3 = EV3 ultrasonic, fixed, pointing straight RIGHT**, face 7 cm right
  of the centre line, housing 10-15.5 cm ahead of the axle (centred in a street it reads ~8.2 cm; measured 7.6);
  **S4 = touch sensor** at the front tip (6.5 cm off centre).
- Body: axle to front tip 20 cm, to back ~3 cm, widest 22 cm (back wheels), track 17 cm. Front width not measured
  (14 cm assumed). Only ~4.2 cm per side in a street when centred.
- Wheel radius 2.065 cm (grid lines 30.48 cm apart read 31.0 cm with the old 2.10). Spins: `SPIN_TRACK = 16.7`
  (measured: 90 deg asked -> ~120 with 21.6, ~88 with 16.3).

**Light sensors (grid lines are dark blue on light blue)**
- Left EV3 in **reflected-red** mode: floor ~21, line ~11-12 -> threshold 17. Its colour/RGB and raw modes update
  too rarely while driving (they missed lines), so only reflected red works.
- Right NXT with the **red LED** (`SENSOR_TYPE.NXT_COLOR_RED`, raw 0-1023): floor ~488, line ~401-409 -> threshold
  445. The `NXTColorSensor` class in `utils/brick.py` only offers full-colour mode; set the type directly.
- Mounting offset: on a line the left sensor triggers `LIGHT_OFFSET = 0.8` cm later than the right when square
  (+0.45 with the robot placed square, ~+0.6 in the street; -0.1 left the robot pointing ~2 deg right). Sides confirmed (S1 is left).

**How the mapping works** (`phase11.py [s1x s1y s2x s2y]`, robot placed by hand: axle on the entrance line,
centred, facing in). Mapping only for now: no driving from or back to the origin.
- Follows the right wall with the ultrasonic. Target = halfway between the start reading and the centred reading.
  Steering asks for an angle toward/away from the wall (2 deg per cm, max 8 deg) and corrects for the sensor being
  ahead of the axle.
- **Every grid line** both light sensors cross resets the along-street position to that line (street lengths come
  from the lines) and sets the heading from the left/right timing.
- **Wall ahead** (touch sensor) with a wall on the right = left corner; right wall gone (confirmed over 3 cm) = drive
  on looking for a wall ahead: bump = right corner, none = end of street. A bump > 4 cm from a grid line, or while
  > 10 deg crooked, stops the run as "not a street wall".
- **Corner turn:** back up from the bump to 7.5 cm before the corner middle, spin part-way, drive, spin the rest:
  left 70 + 20 deg ending 2 cm inside, right 69 + 21 deg ending centred. Both turns are scaled by
  `TURN_SCALE = 0.95` (hand-tuned: they overturned on the street). ~1.5 cm worst clearance on paper.
- After a turn the wall counts up to 3 cm above its first reading until the robot is back near the target (fixed a
  false "end of street" after left turns).
- Stall stop: wheels below 7.5% of the commanded amount for 1.2 s (loosened: wires dragging on walls). 180 s limit.
- Output: printed map (relative and, with s1/s2, in grid coordinates), `phase11_map.json`, every reading in
  `phase11_log.csv`.

**Test history (real robot)**
- 2026-12-03, before the light sensors: with the ultrasonic 11.3 cm out, mapped 1.5 R, 1 L, 3 R, 2 R correctly (the
  run ended at a hand placed in the way). The sensor scraped on turns, so it was moved in to 7 cm.
- 2026-12-04: line test (`line_test.py`, 100 cm at 100 deg/s): both sensors caught 4 of 4 lines.
- **Not yet run on the street:** the grid-line corrections, the 7 cm sensor position and the new wheel radius.

**Helper scripts**
| File | What it is |
|---|---|
| `light_read.py [label]` | Sensors only, no motors: both light sensors (all modes) and the ultrasonic. |
| `line_test.py [cm] [speed]` | Drives straight across grid lines, reports where each sensor saw each line. |
| `turn_calibrate11.py` | `wheel`, `spin [deg] [leftfirst]`, `arc`, `straight` for this robot. |
| `paddle_d_test.py [speed]` | Spins only the paddle (port C) for up to 15 s. |

**Next steps**
1. Full `phase11.py` run on a street; check in `phase11_log.csv` that lines are found ("line" rows) and the
   corrections are small.
2. If the heading from lines looks biased, refine `LIGHT_OFFSET` (compare with the wall-following heading).
3. Retune `TURN_SCALE` if turns still over/under-turn.
4. Origin -> entrance and back (as `phase1.py` did for the turret robot), then Phase 2 (paddle).

## Questions for the TA
- Is "s1 on the left when facing into the street" a fixed rule? Robot start pose at the origin?
- Is the map edge (y = -1 etc.) the table edge?
- What does the map output need to look like?
- Drop-off bucket details; how is "resume on command" given (button on the robot allowed?).
