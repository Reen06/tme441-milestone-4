# TME 441 Milestone 4 · Cleaning up the playpen

Our Arduino Mega 2560 robot starts at an unknown position and heading in a square arena. Its task is to find four tagged cubes, carry each to a narrow return area, flip it twice and push it into place. After the fourth delivery, the robot heads home.

We built on the [Milestone 3 claw and drivetrain](https://github.com/Reen06/tme441-milestone-3). Three fixed landmarks help the robot find its starting pose. Each cube has a unique AprilTag repeated on all six faces, so the robot can recognize a delivered cube from any side and skip it.

[Field setup](#set-up-the-field) · [Arduino sketch](tme441-milestone-4.ino) · [Clone and upload](#clone-and-upload) · [Wiring](#hardware-and-wiring) · [Commands](#serial-monitor-commands) · [Floor checks](#repeat-the-run)

## Set up the field

Mark a **150 × 150 cm** square. Home is the bottom-left corner facing right along +X. Distances refer to the midpoint of the drive axle unless a sensor or cube is named.

```text
             +Y
              ↑
  150   ID 1  ┌──────────────────────────────┐  ID 2
              │                              │
              │   Four cubes, each with      │
              │   its own learned ID         │
              │                              │
    0   Home  └─────────┬──────────┬─────────┘  ID 3  → +X
                        │ 1 2 3 4  │  return slots
  −25                   └──────────┘
              0        50         100       150 cm
```

- Use the [printable tag sheets](docs/april-tags/). Keep a white margin around each pattern and use a consistent print scale for the cubes. The model assumes 8 cm cubes. Recheck the range fit if you change tag size.
- Set the HuskyLens to **Tag Recognition**, turn on **Learn Multiple** and verify the learned IDs on the display. Mount IDs **1** at (0, 150), **2** at (150, 150) and **3** at (150, 0), facing inward and above the cubes. The printed number alone doesn't set the learned ID.
- Teach four distinct cube IDs, for example **4, 5, 6, 7**. Check every face. The firmware considers any positive learned ID outside 1–3, so keep unrelated learned tags out of view.
- Tape a **50 × 25 cm** return area at x = 50–100 cm and y = −25–0 cm. The four slot centres are at x = 57, 69, 81 and 93 cm, all at y = −12.5 cm. Start with this area empty.

## From an unknown start to four deliveries

```mermaid
flowchart TD
    A["Fit the starting pose from three corner bearings"] --> B["Scan for an unhandled cube"]
    B --> C{"Candidate found?"}
    C -->|No| D["Visit another search station"]
    D --> B
    C -->|Yes| E["Centre one face, approach and grip"]
    E --> F["Map other cubes and plan a carry route"]
    F --> G["Choose a clear slot and release"]
    G --> H["Flip, reapproach, flip again and push"]
    H --> I{"Four deliveries recorded?"}
    I -->|No| B
    I -->|Yes| J["Return home facing positive X"]
```

The diagram follows the successful path. [runPlaypen()](playpen.ino) stops early on a failed search, movement or delivery. The default sketch expects **four** completed deliveries. It won't declare success with only two or three cubes.

### 1. Find the field in the robot's coordinate system

The encoders tell us how far we have moved since startup. They can't tell us where we started. [collectCornerSightings()](localization.ino) samples headings 20° apart, keeping the most centred usable sighting of each corner over up to two sweeps. The camera sits 11 cm ahead of the axle, so each observation has a different camera position as the robot turns.

For each possible starting point, `scoreFieldOrigin()` asks how far the local map would have to rotate for each sightline to meet its surveyed corner. A good estimate makes all three rotations agree. `estimateFieldPose()` searches in 10 cm, 2 cm and 0.4 cm increments. Missing landmarks or a root-mean-square disagreement above 2.5° stop the run. That threshold measures how well the bearings agree. Absolute position error must be measured on the floor.

After the fit, [updateOdometry()](odometry.ino) integrates signed encoder changes. We used 8 cm wheels and 1,632.67 encoder counts per wheel revolution. With wheel travel in cm and a 17.5 cm track, the axle travel and heading change are

$$
\Delta s = \frac{\Delta s_L + \Delta s_R}{2}, \qquad
\Delta\theta = \frac{\Delta s_R - \Delta s_L}{17.5}.
$$

The heading change is in radians. [moveWheels()](driving.ino) accepts signed left and right travel in cm and a speed ceiling in cm/s. It brakes each wheel at its target and reports failure on timeout or stall. The [wheel controller](motor_control.h) samples at 20 ms intervals with proportional and integral gains of 0.1 and 0.001 and zero derivative gain.

### 2. Find a cube and line up one face

We scan in 30° steps. If the current view doesn't yield a pickup, [playpen.ino](playpen.ino) starts at the nearest station on a 5 × 5 grid, then follows a serpentine order. Search legs are at most 16 cm. The robot checks sonar and its estimated distance to the tape as it goes.

[measureTag()](camera.ino) uses horizontal centre $u$ and height $h$ in pixels. The bearing is $\arctan((160-u)/250)$ and the forward distance estimate is $3489/h-3$ cm. Dividing by the cosine of the bearing gives slant range. The software rejects estimates above 300 cm. Actual detection range depends on whether the camera can read the tag. A suspect out-of-field estimate can get a second look using a sonar reading within 50 cm.

At an angle, the camera can see two faces of the same cube. Instead of the Milestone 3 push, [alignToSingleFace()](navigation.ino) uses 5 cm lateral adjustments and checks for three centred readings within ±2° with one face visible. The [ultrasonic sensor](sensors.ino) takes over for the 5.5 cm stop.

[moveToGrabPosition()](claw.ino) backs up 16 cm and checks again. If two faces remain, it can move 16 cm right and reapproach. With a single face, it shifts 7.5 cm right to line up the offset claw, verifies the view, lowers the assembly and drives 16.5 cm in. Each lateral move uses a turn, a straight drive and a turn back.

### 3. Plan a route around the other cubes

We keep the closest observation of each mapped cube. Once the claw has picked one up, the code removes its ID from the obstacle map and ignores it in new frames. [planCarryWaypoint()](return_area.ino) tries a straight path first. If blocked, it searches an 11 × 11 grid, ranking paths by distance travelled plus straight-line distance remaining. A segment needs 27 cm of loaded sweep radius plus 9 cm around a mapped cube.

The planner returns the next waypoint. `moveToReturnLane()` drives up to 10 cm at a time and updates the map on the way to y = 33 cm. The robot tries unused slots from left to right and checks the approach lane again before releasing. This model only knows about obstacles it has mapped.

### 4. Work backwards from a slot

Take slot 1 at **(57, −12.5)**. Facing south, the claw is 7.5 cm east of the axle, so the axle aims for **x = 49.5 cm**. We model the cube centre as 20 cm forward at release and allow 2 cm of travel per flip. Of the 20 cm final push, the model assigns 5 cm to closing the backup gap and 2 cm to catching up with the cube. That leaves 13 cm of predicted cube travel.

To centre that travel on the slot, we aim to release at axle **y = −12.5 + 24 + 13/2 = 18 cm**. `blockFitsReturnArea()` checks the predicted footprint before opening the claw. Floor friction, slip and heading drift can all change where the cube actually lands.

After release we back off 9.5 cm, turn 2° counterclockwise and flip. For the second flip we reverse another 20 cm, shift the sonar into line and approach to a 14.5 cm reading. We shift back to the claw, flip again, push forward 20 cm and back away 7.5 cm. After four sequences, `returnToStart()` aims for (0, 0) facing +X with encoder tolerances of 3 cm and 3°.

## Clone and upload

```bash
git clone https://github.com/Reen06/tme441-milestone-4.git
cd tme441-milestone-4
```

1. Open [tme441-milestone-4.ino](tme441-milestone-4.ino) in Arduino IDE 2. Keep the cloned folder name so it matches the main sketch. The other tabs and local headers open alongside it.
2. In Boards Manager, install **Arduino AVR Boards** if missing and choose **Arduino Mega or Mega 2560** with the ATmega2560. The AVR core supplies EEPROM.
3. In Library Manager, install **Encoder** by Paul Stoffregen and **Servo** by Arduino if missing. Add [DFRobot HUSKYLENS 1.0.1](https://raw.githubusercontent.com/Reen06/TME441/fa782549cf82d1ae8d1f6ea4c44ae7661c0c63a5/stages/Milestone%202/reference/HUSKYLENSArduino/HUSKYLENS.zip) using **Sketch → Include Library → Add .ZIP Library**. This ZIP comes from the course archive. We did not record exact versions of Encoder and Servo.
4. Disconnect drive power for the first upload, keep the claw clear and select the Mega's USB port. Click **Verify**, then **Upload**. Close other programs using that port first.
5. Open Serial Monitor at **9600 baud** with **Newline** or **Both NL & CR**. Confirm the startup banner reads `MILESTONE 4`. On reset, send `pos` during the five-second countdown to stay in the menu. **Without input, the robot starts automatically.**

> **Before a floor test**
>
> Keep a power cutoff within reach. During autonomous motion, sending any line such as `stop` requests braking at the next stop check. During a manual menu action, including `flip test`, the firmware waits for the action to finish before processing another line. A serial command cannot interrupt that move.

## Hardware and wiring

We used two independently driven wheels with quadrature encoders. A front-facing HuskyLens locates the tag and a trigger/echo ultrasonic sensor measures the last stretch. The claw sits left of the camera. A servo closes its arm against the cube, while rubber bands raise the assembly as a stepper winch pays out string.

| Connection | Arduino Mega pins | Setup |
| --- | --- | --- |
| Left DC motor driver | 7, 8, 9 | Direction A, direction B, PWM |
| Right DC motor driver | 12, 11, 10 | Direction A, direction B, PWM |
| Left and right encoders | Left 18, 19 · right 21, 20 | Keep each pair in this order and verify forward counts increase |
| HuskyLens | 14 TX3 → RX, 15 RX3 ← TX | UART at 9600 baud, Tag Recognition |
| Front ultrasonic sensor | 22, 23 | Trigger, echo |
| Arm servo | 6 | Signal, 0% closed and 100% open |
| 28BYJ-48 winch via ULN2003 | 24, 25, 26, 27 | IN1 through IN4, 2,048 full steps per output revolution |

The table covers signal wiring. Choose motor drivers and power supplies that match your actuators and use a common signal ground.

### Establish the claw reference

The Mega stores the last commanded arm position and winch step count in EEPROM. Neither tells us whether a gear slipped. Re-establish zero after a rebuild, a missed step or a power loss mid-move.

1. Enter the menu with `pos`. Support the assembly and send `release` to detach the servo and de-energize the winch.
2. Confirm the closed arm lines up with the servo's closed position. Bring the assembly fully down using small downward nudges if needed. Avoid forcing the stepper gearbox.
3. With **both mechanisms physically down**, send `zero` and then `pos`. Check for 0% and 0 rev. If using `lock` instead, expect the servo to drive to its closed endpoint immediately.
4. Check a small move first, such as `open 10` and then `close`. Verify direction and available travel before trying `test arm` or `test assy`. Adjust [claw_settings.h](claw_settings.h) for your mechanism.

## Serial Monitor commands

Send one line at a time, with single spaces and decimal points. The [parser](claw_calibration.ino) ignores case and trims the ends. Use complete numbers because malformed text can be interpreted as zero. Wait for the position report or the end of the camera diagnostic before sending the next command.

| Command | What happens |
| --- | --- |
| `pos`, `show` | Print estimated positions, limits and flip settings. An unknown command prints help. |
| `tags` | Show one camera frame, learned IDs, range estimates, tag classifications and front sonar. |
| `release` | Detach the servo and switch off the stepper coils. Remembered positions stay unchanged. |
| `zero`, `lock` | Declare both positions zero. `zero` detaches the servo. `lock` enables it at closed. |
| `open`, `close` | Go to the configured opening or to 0%. |
| `open 50`, `close 50` | Both target **50% absolute**. Numeric targets span 0–100%, even if the `open` preset is smaller. |
| `up`, `down` | Raise to the configured limit or lower to zero. |
| `up 0.3`, `down 0.3` | Both target 0.3 revolutions above zero, clamped to the current lift limit. |
| `rise`, `fall` | Raise then open, or lower then close. |
| `sync 0 0.7 3` | Command arm %, winch rev and optional seconds together. Omit time or use 0 for the fastest allowed move. Speed limits may extend a request. |
| `nudge -0.05` | Relative winch move in revolutions, capped at ±0.25 per command. Stops at zero but can exceed the upper setting. |
| `force -0.05` | Recovery only. Same increment cap, bypasses **both** position limits. |
| `pickup`, `drop` | Open, lower, grip and lift, or lower and open. A fresh pickup releases anything already held. |
| `test arm`, `test assy` | Close/open/close or lower/raise/lower with a two-second pause at the far end. |
| `test grab` | Pick up a hand-positioned cube, hold for five seconds and release. |
| `flip start`, `flip` | Stage the arm and winch, or stage and perform one flip with wheel backup. |
| `flip test` | Pick up, drop, reverse, turn, flip twice with sonar realignment, push and back away. Wheels move. |
| `run` | From startup, leave the menu and continue into the program. After a serial stop or a completed run, restart the sketch with a new countdown. |

During a run, the firmware discards the line that triggered the stop. Wait for `STOPPED.` and the menu, then send a new command. There is no resume at the interrupted step. A restart clears live tuning. Opening the monitor may also reset the board.

### Tuning without recompiling

These commands change settings in RAM. Use `pos` to inspect them and copy the values you want to keep into [claw_settings.h](claw_settings.h). Each example below is a separate line.

| Commands with our defaults | Meaning |
| --- | --- |
| `arm 100`, `assy 0.7` | Opening preset in percent and lift limit in revolutions. Parser ranges are 0–100 and 0–10 respectively. Mechanical travel can be much smaller. |
| `flip arm start 55`, `flip arm end 0`, `flip arm time 2` | Start %, end % and requested seconds for the arm. |
| `flip assy start 0`, `flip assy end 0.5`, `flip assy time 0.5` | Start rev, end rev and requested seconds for the winch. Targets are limited by `assy` during motion. |
| `flip back at 60`, `flip back cm 5` | Start reversing at 60% of arm travel. Reverse 5 cm. Ranges are 0–100% and 0–20 cm. |
| `fstep 9.5`, `fturn 2` | Retreat after release in cm (0–50), then turn in degrees (−45 to +45, positive counterclockwise). A single `flip` skips this retreat and turn. |

## Repeat the run

1. **Check the geometry.** In [playpen_settings.h](playpen_settings.h), compare the sensor and camera offsets, 20 cm search footprint and 27 cm loaded sweep radius with your build. Use [driving.ino](driving.ino) for wheel calibration and [claw_settings.h](claw_settings.h) for grab and flip geometry.
2. **Check the camera before driving.** Send `pos` during the countdown, then send `tags` from the menu. A `tags` report shows one frame. Repeat it with each sign and cube visible. Check for reserved corners, distinct cube IDs and sensible sonar distances.
3. **Test the claw on its own.** With a hand-placed cube, send `test grab`. For `flip test` use a clear floor with room to reverse, turn and drive forward. Mark the original top face and watch both flips. This test skips the field-boundary check during the second approach.
4. **Launch.** Place four cubes inside the field. Leave room for the initial turn and keep all three corner signs visible during the sweep. Send `run` from the startup menu. Watch for `Corner tag acquired` three times, then `Corner bearing fit RMS`, `Picking up tag` and `Return area slot`.
5. **Check the outcome.** Compare `Blocks removed` against the actual cubes. Measure clearance to the tape after each push, record the final axle position and heading, and repeat from another starting pose. `Cleanup complete.` means the firmware completed its motions and home checks. There is no grip sensor or independent confirmation of cube orientation.

### If a run ends early

| Last message or symptom | What to inspect |
| --- | --- |
| `Missing learned corner ID` | Check learned IDs, mounting height and whether the full sign fits in the camera frame. |
| `Could not centre on just one cube face` | Look for repeated IDs on different cubes, reflections or insufficient sidestep room. |
| `No valid ultrasonic echo` | Check the trigger/echo wiring and whether a flat face is in front of the sensor. |
| `Predicted block placement crosses the return-area tape` | Compare the axle estimate with a floor mark. Check the claw offset, flip travel and wheel calibration. |
| Search ends before four | Check all four IDs and the delivery count. A previously handled ID is skipped. |

The default [main sketch](tme441-milestone-4.ino) uses `LOCALIZE_AT_START = true` and `ORGANIZE_BLOCKS = true` from [playpen_settings.h](playpen_settings.h). For a fixed start, disable localization and place the axle at home facing +X. Disabling organization selects nearest-edge delivery. For continuous stationary readings, set `CALIBRATION_MODE = true` in the sketch, choose `CALIBRATION_TAG_ID` and upload. Restore normal mode and upload again before driving.

## Team and source

[Reen06](https://github.com/Reen06) · [manheluw](https://github.com/manheluw) · [minhthuwu](https://github.com/minhthuwu) · [minhcong-uw](https://github.com/minhcong-uw)

Matthew Ford provided the TME 441 starter code and motor control library. This standalone sketch preserves the firmware from [the team's original project at `fa78254`](https://github.com/Reen06/TME441/tree/fa782549cf82d1ae8d1f6ea4c44ae7661c0c63a5/stages/Milestone%204/tme441-milestone-4).
