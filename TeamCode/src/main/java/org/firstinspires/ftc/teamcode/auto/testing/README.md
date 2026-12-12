# Match Autos: notes for the coach

From Joel. I won't be at the event, so this is what you need to run these Autos, judge how far to trust them, and fix them in the pits.

## Status (read this first)

- These were written with AI help (Claude Code), in one long session on 2026-11-17 to 11-20.
- They **compile**, and every Auto was run start to finish in a **simulation** (a fake robot and clock) and checked with a **geometry script** for clearance from the hive, flowers and walls.
- **Blue E1 has run on a robot on the blue field and worked as designed (the coach's report, issue #176). For the other 14, no robot result is written down.** The flower stops and timing were tuned on our practice field using the "Mirror" test Autos in `testingOps/`. The real field may differ.
- **`Blue D6 - Garden D1` (issue #156, 2026-11-27) is the newest and the least checked, and it was changed once already** after the coach's first field test (a comment on #156: shoot the 4th POLLEN faster, turn left and run along the rear wall into the garden, rev the flywheel to 1200 RPM after leaving the garden). It compiles, it was run start to finish in a simulation (a fake robot and clock) in its normal run, in STEP mode, in drive-only mode, as red, and for each "out of time" branch, and its paths were checked with a geometry script. The 12 older Autos were run through the same simulation before and after the change, and every state change and every motor, servo and path command was identical. **The garden approach, the intake timing and the D1 shot spot are starting guesses** (see the `TODO`s at the top of `BiobuzzAuto.java`).
- **Recommendation:** run each Auto you might use in **STEP mode** at the event's practice field before matches. If there's no chance to test, use **`Shoot Park`** (or `Move Park`), not `3 Volley`.

## What's here

16 Autos: 4 start spots × 3 routines, plus two garden Autos (`Blue D6 - Garden D1` and its red twin `Red C1 - Garden C6`, routine `GARDEN_D1`, issue #156), plus two `Shoot Park` Autos that start on the other side of the flower (`Blue E1 - Shoot Park` and `Red B6 - Shoot Park`, start spot `FLOWER_ZONE_SIDE`, issue #176). All 16 run the same code in `BiobuzzAuto.java`, and each small file only selects the alliance, spot and routine. **Where the files are (moved 2026-11-24):** `BiobuzzAuto.java` and the D1, C6, E1, B6 and `3 Volley` Autos are in this folder (`auto/testing/`). The D6 and C1 `Move Park` and `Shoot Park` Autos are one folder up, in `auto/`, and import `BiobuzzAuto` from here, so **do not delete this folder**.

| Routine | Does | Est. time | Match-ready? |
|---|---|---|---|
| **Move Park** | Start → our loading zone. LEAVE + PARK. | ~4 s | Yes, once checked on the field |
| **Shoot Park** | Shoot the 4 preloaded POLLEN, then park. **From D1 / C6 / E1 / B6 it first waits for the hive** (known risk 7). | ~8–10 s (D1 / C6 / E1 / B6: waits up to 24 s first) | Yes, once checked. **Default choice.** |
| **3 Volley** | Shoot, flower A, shoot, flower B, shoot, park. | **~35 s** from D6/C1, less from D1/C6 | **No.** Runs past 30 s (see below). |
| **Garden D1** (`GARDEN_D1`, D6 start only) | Shoot (faster), rotate left and run along the rear wall into our GARDEN in the top-right corner taking in its POLLEN, rev the flywheel to 1200 RPM on the way out, back down the right side of the hive to tile D1 and shoot again, park. If out of time after the garden: skip the D1 shot and park. | **~24 s** if the camera never locks (simulated), **~20 s** with a lock (worked out, not measured) | **Not yet.** New, never run on a robot. Close to the 30 s limit. |

| Start spot | Tile / wall | Robot faces |
|---|---|---|
| **Blue D6** | D6, rear wall (our usual blue start, from `FieldConstants`) | down, at the hive |
| **Blue D1** | D1, audience wall, straight across from D6, about ½ in from the blue flower | up, at the hive |
| **Red C1** | C1, audience wall (our usual red start, from `FieldConstants`) | up, at the hive |
| **Red C6** | C6, rear wall, straight across from C1, about ½ in from the red flower | down, at the hive |
| **Blue E1** (issue #176) | E1, audience wall, **one tile to the right of D1**, about ½ in from the same blue flower (now on the robot's left). `Shoot Park` only. Ran on the blue field and worked as designed. | up, at the hive |
| **Red B6** (issue #176) | B6, rear wall, **one tile to the left of C6**, about ½ in from the same red flower (on the robot's left). `Shoot Park` only. Not run on a red field yet. | down, at the hive |

Driver Hub names follow the pattern **`<Spot> - <Routine>`**, for example `Blue D6 - Shoot Park`, listed under the **Auto** group. **The four `3 Volley` Autos have been hidden (`@Disabled`) since 2026-11-21, so the list has the 8 `Move Park` and `Shoot Park` Autos, plus `Blue D6 - Garden D1`, `Blue E1 - Shoot Park` and `Red B6 - Shoot Park` (they fit the same pattern: the start spot, then the routine).** The list as it appears on the Driver Station is in `TeamCode/docs/biobuzz-driver-station-autos.md`. Issue #112 flags the four D1 and C6 Autos "Remove or fix heading" `[#112]`. Blue parks in the blue loading zone (F2), red in the red loading zone (A5). Both come from `FieldConstants.parkPose()`, the same as `AutoLeaveAndPark`.

**Fallbacks** (not run by `BiobuzzAuto`; `AutoLeaveAndPark` and `AutoEmergencyLeave` are in this folder, and the four Drive Forward 24in / Reverse 12in copies are in `auto/`, one folder up): `AutoLeaveAndPark` (LEAVE + PARK from D6/C1; currently `@Disabled`), and `Drive Forward` (`AutoEmergencyLeave`, drives 24 inches measured by the Pinpoint, with a timed backup; no Pedro, LEAVE only), which is now `@Disabled` (issue #136) because it does not know the alliance, and every Auto on the Driver Station has to name its alliance. Four copies of it do (issue #114), and they are the backups on the Driver Station: `Blue - Drive Forward 24in`, `Red - Drive Forward 24in`, `Blue - Drive Reverse 12in` and `Red - Drive Reverse 12in` (`AutoBlueDriveForward24` and so on). They are "dumb" Autos with no tile or grid reference: the robot drives 24 inches straight from wherever it starts, forward (back against a wall) or backward (intake against a wall), and tells the TeleOp the alliance. They do not hand over a heading, so field-centric drive is only right if the robot started facing down the field map on blue or up on red (see the header of any of the four files).

## Running one at the event

**Setup**
1. Select the Auto for **our alliance and the tile we're starting on.** Wrong alliance means it aims at the other hive and parks on the wrong side.
2. Robot touching the wall, centered in the tile, facing the hive, **4 POLLEN** loaded.
3. The **turret must point straight ahead when the robot is powered on.** Its zero is wherever it pointed at power-up.
4. Power on **at least 30 s before INIT** so the Limelight boots.
5. Press INIT and don't touch the robot afterward (INIT re-zeroes the Pinpoint).

**INIT screen should show:** our alliance, tile and routine at the top. `Mode: NONSTOP`, `Actions: ON`, `Hive visible: YES` (shooting routines only), and **no `NOT TUNED` warning**.

**Defaults are match settings.** With no buttons pressed it runs NONSTOP with shooting and intaking on. The gamepad 1 buttons during INIT are for **testing only**:

| Button | Effect |
|---|---|
| A | STEP mode: stops after every drive until A is pressed again. **Never in a match** (no one can press A during Auto, so the robot just stops). |
| B | NONSTOP (default) |
| X | Drive only: shots and picks become short pauses. Useful for checking paths without balls. |
| Y | Shooting + intaking on (default) |

**Park spot (issue #172) is for matches too.** D-pad on gamepad 1 during INIT: **Left / Right** slide the park spot 14 inches along the wall (`FieldConstants.PARK_OFFSET_INCHES`), **Up** goes back to the **middle** (default). Each press picks a spot, it does not add up. The numbers are blue numbers, and red is rotated 180 degrees, so the same button slides red the opposite way on the field. The `Park spot` line on the INIT screen says where the robot really goes. It does nothing after START.

**After every run**, the Driver Hub keeps a run log on screen. A photo of it is the fastest way to see what happened:
- `SHOT (locked at 1.2 s, 1250 RPM, 4 dips, lift at 1.8 s (dips))`: normal shot. Dips ≈ balls fired. `lift at` is how many seconds into the feed the gate lifted for the last ball, and the word in brackets says what started it: `(dips)` = the first 3 balls were out (3 flywheel dips and the flywheel had recovered), `(timer)` = the feed time (`FEED_SECONDS`) ran out first, like before the early lift was added. If you always see `(timer)`, the balls are too light to make a dip, so the early lift does nothing.
- `locked at -1.0 s`: the camera never locked, so it fired from the pre-aimed turret angle.
- `SKIPPED: flywheel never reached speed` / `out of time` / `CUT SHORT`: self-explanatory.
- `Drives that timed out`: a drive took >8 s (blocked or stuck).

## Known risks

1. **3 Volley is too long.** Estimated ~35 s. A built-in cutoff skips or cuts short any shot or flower after **24 s** so it can still park, which means shot 3 will usually be skipped, and it may still miss the park. Don't run it in a match until a nonstop run on a real field comes in under ~28 s.
2. **Flower bar.** If the robot drives straight instead of curving or drifts off its path, the flower bar's UP position is wrong and it's dragging. Quick fix: set `USE_FLOWER_BAR = false` in `BiobuzzAuto.java` (only affects 3 Volley picks). Proper fix: tune the bar with `FlowerPickerAlpha`.
3. **Shaking at stops.** Pedro actively holding a stop made the robot shake on our practice field, so holding is off (`HOLD_AT_STOPS = false`): the drive motors just stop at each stop. If shaking shows up anyway, Foresight needs re-tuning on a fresh battery.
4. **The flower start spots (D1 / C6, and E1 / B6 on the other side of the same flower) are tight.** The robot starts about ½ in from the flower. Every path from there drives straight off the wall first, and the geometry check shows it never gets closer than where it started, but it has to be placed carefully: centered in the tile, square to the wall. From these spots the robot parks facing the way it started, and shot 3 in the 3 Volley is taken from a spot a little way out (not jammed against the flower). **E1 / B6 (issue #176):** the flower is on the robot's LEFT, so the curve to the loading zone only ever moves away from it (about 40 in long, against about 60 in from D1). A geometry script checked that it never goes left of the start or below it, for the middle park spot and both side spots. Blue E1 ran with the start spot (one tile right of D1) and the curve's second control point as written, and worked as designed (the coach's report, issue #176). Red B6 uses the same numbers turned 180 degrees and has not run on a red field (we only have a blue-sided field): run it in STEP mode the first time a red field is available (`// TODO (issue #176)` in `BiobuzzAuto.java`). E1 / B6 can only do `Move Park` and `Shoot Park`: `3 Volley` and `Garden D1` stop with an error, because their flower paths are made for D1 / C6.
5. **Shot 2 turret swing (3 Volley).** On 11/16 the turret limits changed from ±120° to −110° (right) / +180° (left). The hive is behind the robot at shot 2, so the turret now swings **left and stops at its +180° limit**, about 11° short of the hive (it can't go past the limit). The camera can't finish the aim from there, so shot 2 fires after the lock timeout (1.5 s since issue #183, it was 3 s), 11° off. Expect `locked at -1.0 s` for shot 2 in the run log. It may still score, since the hive forgives about 5–13°. This hasn't run on the robot: before using 3 Volley, check in STEP mode that the turret cables are OK at +180° and whether shot 2 balls go in.
6. **Field estimates.** Field size (141.5 in), loading-zone size and hive position come from Pedro's field image and the manual, not a tape measure (issue #55 in `FieldConstants`).
7. **D1 / C6 / E1 / B6 Shoot Park waits for the hive (issues #146, #176).** At D1 / C6 / E1 / B6 our hive cell is down until our partner tips the hive, so shot 1 does not start until the camera has seen our hive for `HIVE_SEEN_HOLD_SECONDS` in a row. If that has not happened by `GIVE_UP_WAITING_FOR_HIVE_SECONDS` (24 s, raised from 20 s in issue #178), the robot keeps the 4 pollen and parks (run log: `SKIPPED: the hive never showed up`). On the INIT screen, `Hive visible: NO` is normal for these four start spots. Blue E1 ran on the blue field and worked as designed (the coach's report, issue #176; details of the run are not recorded); Red B6 has not run on a red field because only a blue-sided field is available. The trigger is the camera seeing our tags, so on the field, with our cell down, check once that INIT really says `NO`. The 24 s is the coach's number. It is also `SKIP_ACTIONS_AFTER_SECONDS`, so at 24 s the out-of-time rule runs first and logs the same skip message; a hive that appears late may get a shot cut short at 24 s, and the park must fit in the last 6 s. The park drive (about 4 s) and one shot (about 8 s) still need timing (`// TODO` next to the constant). D6 / C1 do not wait.
8. **Garden D1 (issue #156, changed after the coach's first test).** Everything about the garden is read from the manual's drawing, not measured:
   - **How it takes the POLLEN.** After shot 1 the robot **rotates left** while it leaves the wall (it cannot turn in place, its back is on the wall, so it dips down off the wall first), then drives toward the right side **facing right with its left bumper along the rear wall** (`GARDEN_WALL_GAP_INCHES`, 0.25 in). It stops at `GARDEN_APPROACH_X_INCHES` (118), just before the line of POLLEN (X about 130 to 141), then **sweeps 14 in down the line into the corner** with the intake on, so the balls are straight ahead of the intake. We do not know how wide the intake is or how many balls it reaches on the wall side, and the ball in the very corner is the hard one. The sweep is a short drive, so the robot never gets fast. Pedro can limit its speed, but our code does not use that anywhere yet, so ask before adding it.
   - **Faster shots.** The coach saw the 4th ball leave after the robot had started to move. The Garden D1 shots run the intake the whole feed (`GARDEN_FAST_FEED`) for `GARDEN_FEED_SECONDS` (2.5 s) instead of pacing it by the flywheel for `FEED_SECONDS` (3.0 s), so the balls follow each other quickly. The robot still waits for the feed, the lift and the `CLEAR_LAST_BALL` time (issue #158) before it moves. If the flywheel dips so much that the later balls fall short, set `GARDEN_FAST_FEED` to `false`.
   - **The flywheel.** It stops when shot 1 ends and revs to `GARDEN_LEAVE_FLYWHEEL_RPM` (1200) as the robot leaves the garden, so it is close to shooting speed at D1 (`GARDEN_FLYWHEEL_OFF_AT_GARDEN`; `false` keeps it spinning at 1300 like the other Autos).
   - **4 balls at most (rule G407).** The robot must not hold more than 4. Shot 1 has to empty it before the garden pick. If balls are left after shot 1, shorten the sweep or the pick.
   - **The shot from D1 needs the camera to see the blue hive from the audience side.** Which cell is raised at the start, and which side it faces, is still on the "facts we still need" list in `biobuzz-auto-strategy.md` (section 4). If the camera never locks, the shot fires after `LOCK_TIMEOUT_SECONDS` from the pre-aim angle at `PRE_REV_FLYWHEEL_RPM` (the run log says `locked at -1.0 s`).
   - **Time.** About 24 s if the camera never locks (simulated), about 20 s if it does (worked out, not measured). **Both numbers were made before issue #158 added `CLEAR_LAST_BALL`** (`LAST_BALL_CLEAR_SECONDS`, 0.75 s, after each shot), so add about 1.5 s for the two shots and **time it again on the robot**. Shot 2 should start about 16 s in. The 24 s cutoff (`SKIP_ACTIONS_AFTER_SECONDS`) skips the D1 shot, and after the garden it drives straight to park, so it still parks. If it keeps running long, lower `GARDEN_PICK_SECONDS` and `GARDEN_FEED_SECONDS`.
   - **Getting to the wall sooner (issue #167, after the coach's second field test).** The video showed the robot only flush with the rear wall about 36 in into the 48 in drive from D6, so the front-left corner pushed the first POLLEN instead of funneling it, and in 2 of 4 runs it stopped short. The old curve dipped about 22 in off the wall, turned late and met the wall at a 12 degree angle at the very end. The new numbers (`TO_GARDEN_CONTROL1` 82 / 115, `TO_GARDEN_CONTROL2` 88 / the wall line, turn 0.20 to 0.55) dip about 16 in, finish the turn by X 90 and arrive **parallel** to the wall: the robot is within 1.5 in of the wall from X 105 on (70% of a 43 in drive, it was 92% of 46 in) and has about 16 in of wall-hugging drive before the first POLLEN (about 7 in before). **Not run on a robot yet.** The cause of the 2 "stopped short" runs is **not known**: in STEP mode write down `Last stop / error (in)` after the garden stop and the run log's `Drives that timed out`. The other two items in #167 (the corner drive is too long, and the D1 drive is about 12 in short) are not changed yet.
   - **The two left turns.** The robot turns left from facing down to facing right while it leaves D6, and from facing right to facing up while it goes to D1 (or to park). Each turn waits until the robot is clear of the walls. **The first turn (leaving D6) was changed for issue #167:** the geometry script says its rear corners now pass about **4.4 in** from the rear wall (they were 8.3 in), and the second turn (to D1 or park) stays at least 13 in from the wall. If the robot clips the rear wall in the first turn, lower `TO_GARDEN_CONTROL1_Y` (112 gives 5.7 in of room); moving the turn later does not help. If it clips a wall in the second turn, change the `GARDEN_TO_D1_TURN_..._FRACTION` numbers.
   - **The drive to D1 is the longest drive of any Auto** (about 130 in, down the right side of the hive and under it, ending by backing into D1 facing up). The geometry script says it stays at least 4.4 in from the hive and the flowers, but the hive and flower sizes are estimates. Check it in STEP mode first. `LEG_TIMEOUT_SECONDS` (8) is plenty for it on paper (about 4.5 s).
   - **Red** is `Red C1 - Garden C6` (`AutoRedC1GardenC6`: `StartSpot.MAIN`, red, `GARDEN_D1`). It adds no numbers: the poses and paths are the blue ones turned 180 degrees, so the sweep runs along the audience wall into the bottom-left corner and shot 2 is from tile C6. A 180 degree turn keeps both turns as LEFT turns. It has never run on a robot. Test it on its own: the red garden, the C6 shot and the left side of the hive are a different part of the field than the blue test checked.

## Quick fixes in the pits

Everything adjustable is at the top of **`BiobuzzAuto.java`**. One change there applies to all 15 Autos (the garden numbers only change the garden Auto, and the E1 / B6 numbers only change those two).

| Symptom | Change |
|---|---|
| 3 Volley runs long | Lower `FEED_SECONDS` (3.0) and `FLOWER_PICK_SECONDS` (2.5) |
| Not all 4 balls leave | Raise `FEED_SECONDS` |
| 4th ball leaves 2 to 3 s after the 3rd (it waits for the `FEED_SECONDS` timer) | `EARLY_LIFT_ENABLED` (true) lifts as soon as `BALLS_BEFORE_LIFT` (3) balls are out. Check the run log says `(dips)`. If it says `(timer)`, no dip was seen: lower `FEED_SECONDS` instead (starting guess, time it) |
| Balls left in the chute, or the 4th ball falls short, after the early lift | Set `EARLY_LIFT_ENABLED` to false (the timer lifts, like before). The dips are miscounting |
| Camera slow to lock, shot fires off-target | Raise `LOCK_TIMEOUT_SECONDS` (1.5 since 2026-12-11, issue #183; it was 3.0) |
| Wants to park sooner | Lower `SKIP_ACTIONS_AFTER_SECONDS` (24) |
| D1 / C6 / E1 / B6 gives up waiting too early or too late | `GIVE_UP_WAITING_FOR_HIVE_SECONDS` (24) |
| D1 / C6 / E1 / B6 starts the shot on a flicker of the camera | Raise `HIVE_SEEN_HOLD_SECONDS` (0.3) |
| E1 / B6 start is too close to (or too far from) the flower | `START_ZONE_SIDE_X_INCHES` (one tile right of D1), then re-place the robot |
| E1 / B6 curve to the zone clips the flower or looks wrong | `ZONE_SIDE_TO_PARK_CONTROL1_X/Y` (106.1 / 30) and `ZONE_SIDE_TO_PARK_CONTROL2_X/Y` (110 / 30) |
| Flower bar dragging | `USE_FLOWER_BAR = false` |
| Bar too late or too early at a flower | `FLOWER_A_BAR_DOWN_INCHES` (20) / `FLOWER_B_BAR_DOWN_INCHES` (0) |
| Not reaching into a flower / pushing it | `FLOWER_A_CREEP_INCHES` (5) / `FLOWER_B_CREEP_INCHES` (8) |
| Hits the hive or a flower on a drive | Note which drive (STEP mode), then adjust that path's stop or control points in the "Field spots" section |
| Garden D1: misses some of the garden's POLLEN | `GARDEN_WALL_GAP_INCHES` (0.25), `GARDEN_APPROACH_X_INCHES` (118), `GARDEN_CORNER_GAP_INCHES` (0.6), `GARDEN_PICK_SECONDS` (1.0) |
| Garden D1: the intake starts too late or too early | `GARDEN_INTAKE_ON_INCHES` (12) |
| Garden D1: the 4th ball still leaves late, or the later balls fall short | `GARDEN_FEED_SECONDS` (2.5), `GARDEN_FAST_FEED` (true) |
| Garden D1: the flywheel is not ready at D1 | `GARDEN_LEAVE_FLYWHEEL_RPM` (1200), `GARDEN_FLYWHEEL_OFF_AT_GARDEN` (true) |
| Garden D1: the D1 shot misses or the camera cannot see the hive | `D1_SHOT_X_INCHES` (80), `D1_SHOT_Y_INCHES` (20) |

Change one thing at a time, redeploy, and re-check in STEP mode.

## How the code is organized

- `BiobuzzAuto.java`: the complete Auto (an iterative OpMode state machine): Pedro paths, the shot sequence (same as `ShootAndParkAuto`), flower picking, the 24 s cutoff, step mode, telemetry. Not listed on the Driver Hub by itself.
- 16 thin subclasses (`AutoBlueD6GardenD1` is the 13th: `super(VisionSubsystem.Alliance.BLUE, StartSpot.MAIN, Routine.GARDEN_D1);`, and `AutoBlueE1ShootPark` and `AutoRedB6ShootPark` are the 14th and 15th: `super(VisionSubsystem.Alliance.BLUE, StartSpot.FLOWER_ZONE_SIDE, Routine.SHOOT_PARK);`, and `AutoRedC1GardenC6` the 16th: `super(VisionSubsystem.Alliance.RED, StartSpot.MAIN, Routine.GARDEN_D1);`), e.g. `AutoBlueD6ThreeVolley`:
  `super(VisionSubsystem.Alliance.BLUE, StartSpot.MAIN, Routine.THREE_VOLLEY);`
  `StartSpot.MAIN` = D6 (blue) / C1 (red). `StartSpot.FLOWER` = D1 (blue) / C6 (red), across the field in the same column, next to our flower. `StartSpot.FLOWER_ZONE_SIDE` = E1 (blue) / B6 (red), the other side of that same flower, one tile closer to our loading zone.
  This is one level of `extends`. I know `CLAUDE.md` says no base classes. I did it this way because 12 copies of a ~1000-line file couldn't be kept in sync.
- **Field positions are written once, in blue coordinates.** Red is the 180° rotation about the field center (`x → 141.5−x`, `y → 141.5−y`, heading + 180°), the same rule as `FieldConstants.makePose()`. Not a mirror.
- Pedro's Follower owns the drive motors and the Pinpoint. `DriveSubsystem` and `PinpointSubsystem` aren't used.
- The practice-field test Autos in `testingOps/` (`ThreeVolleyMirrorAlpha`, `OneVolleyParkMirrorAlpha`, `TwoVolleyRearFlowerMirrorAlpha`, `TwoVolleyWallFlowerMirrorAlpha`, all `@Disabled`) were built for our practice-field layout. **They should not be run in a match.**
