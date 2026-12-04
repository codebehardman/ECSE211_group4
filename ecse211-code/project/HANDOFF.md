# ECSE 211 final project: status as of 2026-12-04

Branch `final-project-mapping`, code in `ecse211-code/project/`.
On the robot the scripts live in `/home/pi/Documents/ecse211-code/labs/` (next to `utils/` and `stop_robot.py`).

## TL;DR
- **Phase 1 works end to end** on three layouts: `python3 phase11.py s1x s1y s2x s2y origin` drives from (0,0) to
  the entrance, maps the street, and drives back to the origin. Last full runs: 178-252 s, correct maps. The robot
  still touches walls now and then (mostly in right turns) and recovers.
- **Phase 2 works end to end**: `python3 phase2.py <map>.json 700 origin s1x s1y s2x s2y d1x d1y d2x d2y` drives
  from (0,0) into the street with the paddle on, follows the saved map, parks at the drop-off on the bottom edge,
  dumps (gate on port A), and drives home. Full runs: 259-308 s.
- Working version of Phase 1 is tagged `phase1-197s` (roll back there if a change makes things worse).
- Open issues: right turns graze the far wall (25 cm front in a 30.5 cm street); total time; parking distance from
  the edge (being tuned); the board left of the origin is narrower than a full tile.

## Current robot (rebuilt, no turret)

**Hardware**
- Ports: **B = left wheel, D = right wheel** (`MOTOR_DIRECTION = -1`), **C = paddle** (collects in the positive
  direction, run at 700 deg/s), **A = dump gate**.
- Sensors: **S1 = left light sensor (EV3 colour, reflected red)**, **S2 = right light sensor (NXT colour, red LED)**,
  both 7 cm ahead of the axle pointing down, ~18.5 cm apart; **S3 = EV3 ultrasonic, fixed, pointing straight RIGHT**,
  face 7 cm right of the centre line, housing 10-15.5 cm ahead of the axle (centred in a street it reads ~8.2 cm);
  **S4 = touch sensor** on the front, left of centre (it misses walls hit with the front-right).
- Body treated as a **27 x 22 cm rectangle**, axle 2 cm from the back (25 cm to the front); wheels and motors stick
  out on the sides. The touch sensor fires ~23 cm ahead of the axle (`TOUCH_AHEAD`).
- Wheel radius 2.065 cm, `SPIN_TRACK = 16.7` (spins calibrated at 90 deg/s).

**Light sensors (grid lines are dark blue on light blue)**
- Left EV3 reflected red: floor ~21, line ~11-12, threshold 17 (its colour/raw modes update too rarely while driving).
- Right NXT with the red LED (`SENSOR_TYPE.NXT_COLOR_RED`, raw): floor ~488, line ~401-409, threshold 445.
  `utils/brick.py`'s `NXTColorSensor` only offers full colour: set the type directly.
- `LIGHT_OFFSET = 1.0` cm (left sensor triggers later when square). Each line resets the position along the street
  and the heading. Lines more than 8 cm from where the position says are ignored (snow / marks).

**Running safely**
- Start detached: `ssh pi@dpm-70.local 'cd /home/pi/Documents/ecse211-code/labs && (setsid nohup python3 phase11.py 1 3 1 2 origin > phase11_out.txt 2>&1 < /dev/null &)'`
- Stop: `ssh pi@dpm-70.local 'pkill -f "[p]hase11.py"; cd /home/pi/Documents/ecse211-code/labs && python3 stop_robot.py'`
  (same with `[p]hase2.py`). Every script stops motors, paddle and gate in `finally`.
- Read `<script>_out.txt` and the CSV log afterwards.

**Phase 1: `phase11.py` + `turret_map11.py`**
- `python3 phase11.py s1x s1y s2x s2y origin` (s1 on the robot's left driving in). Start: axle on (0,0), facing +y.
  Without `origin` the robot is placed by hand at the entrance and only maps.
- To the entrance: along y, spin, 1 tile into the entrance, at 300 deg/s, steering by the grid lines.
- Mapping: right-wall following (target = halfway between the start reading and centred). Touch with a wall on the
  right = left corner. Right wall gone = drive on looking for a wall ahead (steered by lines): bump = right corner;
  none and nothing on the right = end; none but a wall on the right = misread, keep mapping.
- Corner turn: back up from the bump to 13.6 cm before the corner middle, spin 50 deg, drive ~21 cm, then the last
  spin in 3 deg steps checking the right wall (within 6 deg of the plan). `TURN_SCALE` left 1.00 / right 0.95.
  A touch during a turn: stop, back off 2 cm, finish with the planned angle, and the lost distance is taken off the
  position. After a turn: if the right wall is 3+ cm too close, sidestep left (15 deg spin, forward, spin back).
- A touch that can't be the wall ahead (off the grid or crooked) is taken as the left wall: back off 3 cm, turn
  8 deg right, carry on (3 per piece, then stop). Wall-slope headings trusted up to 35 deg.
- Way back: plans on a half-tile grid around the street's wall boxes (all squares next to the street), keeps the body
  2 cm off boxes and the bottom/right edges and half a tile right of x = 0 (the left edge is close), spins only where
  the whole spin circle is clear. A touch: back up, mark the square blocked, re-plan (3 times). Ends on (0,0)
  facing +y where possible (facing +x on layouts where only that fits).
- Time limit 300 s from the origin. Output: printed map (relative + grid), `phase11_map.json`, `phase11_log.csv`.

**Phase 2: `phase2.py`**
- `python3 phase2.py <map>.json 700 origin s1x s1y s2x s2y d1x d1y d2x d2y`. Start at (0,0) facing +y, **gate closed**
  (its start position is taken as closed). Saved maps on the robot: `street_snow_test.json`,
  `street2_snow_test.json`, `street3_snow_test.json` (copy `phase11_map.json` after a good mapping run).
- Paddle on at the spin towards the street, off at the exit line.
- Street: no bumping into the wall ahead. Uses the map to stop at each turn start and turn there (same corner turn
  and sidestep as Phase 1), follows the right wall, steers straight by the grid lines where the wall ends. Touches on
  straights: within 10 cm of a turn start = turn there; otherwise back off and turn away (3 times).
- Drop-off (only on the bottom edge, y = -1, facing +y): along the bottom row facing -x, then turns in 5 deg steps,
  backing up between them so the front-right corner stays under the boxes; ends facing +y with the back
  `PARK_BACK_GAP` (2 cm planned) from the edge, centred between d1 and d2. One wheel goes ~2-3 cm over the edge
  mid-turn: someone must be ready to catch it.
- Dump (`gate_test.py`'s `move_to`): gate -30 then +55 (to +25 past closed), three times, then closed.
- Leaves the drop-off by the same steps in reverse, then home as in Phase 1. Time limit 420 s.

**Helper scripts**
| File | What it is |
|---|---|
| `light_read.py [label]` | Sensors only: both light sensors (all modes) and the ultrasonic. |
| `line_test.py [cm] [speed]` / `line_test.py correct ...` | Drives across grid lines, reports each sighting / steers by them. |
| `turn_calibrate11.py` | `wheel`, `spin [deg]`, `arc`, `straight` for this robot. |
| `paddle_d_test.py [speed]` | Paddle (port C) only. |
| `gate_test.py [deg] [back]` / `gate_test.py -30 shake 3 closed=E endopen` | Dump gate (port A) only; fast moves land on exact positions. |

**Test history (real robot, 2026-12-04)**
- Layout 1 (s1 (1,2), s2 (1,1)): 2.5 L, 1 R, 2 R, 2.5 end. Phase 1 origin -> map -> origin 223 s, then 197 s with
  faster open-floor legs (tag `phase1-197s`). Phase 2 full runs 259 s and 279 s.
- Layout 2 (s1 (1,3), s2 (1,2)): 1.5 R, 1 L, 2 L, 1 R, 2 R, 2.5 end. Phase 1 needed several fixes (touched turns,
  early-stopping step turns, sidestep); final runs 241 s and 252 s. Phase 2 full run 308 s, 7 recovered touches.
- Layout 3 (same entrance): 6.5 R, 2.5 end. Phase 1 178 s; the way home came in facing -x and nearly went off the
  left edge (fixed: half-tile margin). Phase 2: the straight before the right turn corrected its position on the
  wrong grid (fixed); not yet re-run.

**Next steps**
1. Re-run Phase 2 on layout 3 with the grid fix; check the parking gap (2 cm planned).
2. Speed: parking/leaving in 10 deg steps and faster backing (~35 s), faster corner moves and spins on open floor
   (~15 s), then in the street (~25 s, riskier).
3. Right turns: they graze the far wall almost every time; a shorter front or a bumper across the whole front
   (so the touch sensor sees every hit) would help most.
4. Pause between phases / resume on command.

## History: the earlier turret robot (for reference only)

### Robot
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

### Running safely
- Start scripts detached so they can be stopped at once:
  `ssh pi@dpm-70.local 'cd /home/pi/Documents/ecse211-code/labs && (setsid nohup python3 turret_map.py > turret_map_out.txt 2>&1 < /dev/null &)'`
- **Stop** (replace the name; the `[t]` stops pkill from matching its own shell):
  `ssh pi@dpm-70.local 'pkill -f "[t]urret_map.py"; cd /home/pi/Documents/ecse211-code/labs && python3 stop_robot.py'`
- Every script stops the motors in a `finally` block (Ctrl+C / pkill / errors).
- After a run, read `<script>_out.txt` and the CSV log (every reading, turret angle commanded + actual).

### Files (`ecse211-code/project/`)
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

### How `turret_map.py` works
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

### How `phase1.py` works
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

### Test history (real robot, 2026-12-01/02)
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

### Next steps (in order)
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

## Questions for the TA
- Is "s1 on the left when facing into the street" a fixed rule? Robot start pose at the origin?
- Is the map edge (y = -1 etc.) the table edge?
- What does the map output need to look like?
- Drop-off bucket details; how is "resume on command" given (button on the robot allowed?).

