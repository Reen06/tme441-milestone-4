# TME 441 Milestone 4 · Cleaning up the playpen

In [Milestone 3](https://github.com/Reen06/tme441-milestone-3) we got our Arduino Mega 2560 robot to pick up a cube and flip it. For Milestone 4 we had to find four cubes, carry them one at a time to a 50 × 25 cm return area, flip each one twice and push it into place. Once we moved the last cube, the robot had to drive home.

Home was always the bottom-left corner, but we could start the robot anywhere it had room to turn, facing any direction. The encoders only tracked wheel travel, so we needed a way to figure out where we started. We put an AprilTag at each of the other three corners and had the robot turn in place to find them.

[Field layout](#field-layout) · [Arduino sketch](tme441-milestone-4.ino) · [Upload](#clone-and-upload) · [Wiring](#hardware-and-wiring) · [Serial commands](#serial-monitor-commands) · [Floor tests](#repeat-the-run)

## Field layout

![Overhead plan of the 150 cm square playpen. Home is at the lower left facing right. Tags 1, 2 and 3 mark the other corners clockwise. Four example cubes sit inside the field and four return slots sit below it.](docs/playpen.svg)

The dashed lines show the directions to the three tags as the robot turns. The robot and cube positions are examples. We measure the robot's position at the midpoint of the drive axle.

Tape off a **150 × 150 cm** square. Measure from home at **(0, 0)**, with +X to the right and +Y up the drawing.

- **Corner tags.** Mount ID 1 at (0, 150), ID 2 at (150, 150) and ID 3 at (150, 0). Face them inward, high enough for the camera to see over the cubes.
- **Cubes.** We used 8 cm cubes with the same tag on all six faces of each cube. Give each cube a different ID so we can skip it after delivery, even after it's flipped. Print the [AprilTags](docs/april-tags/) at a consistent scale with a white border.
- **Return area.** Extend the tape 25 cm outside the field between x = 50 and 100 cm. Leave this area empty. The four dots mark the midpoints of the planned pushes at x = 57, 69, 81 and 93 cm, all at y = −12.5 cm.

Set the HuskyLens to **Tag Recognition** and turn on **Learn Multiple**. Check the IDs on the camera display as you teach it each tag. The sketch uses the learned ID, which can differ from the number in the image filename. We reserved 1–3 for the corners. Any other positive ID can be a cube, so keep unrelated tags out of view.

## Navigation and pickup

<details>
<summary>Control flow for a full run</summary>

```mermaid
flowchart TD
    Start["Locate the robot from the three corner tags"] --> Scan["Scan for a cube we haven't moved"]
    Scan --> Found{"Cube in view?"}
    Found -->|No| Move["Try the next search position"]
    Move --> Scan
    Found -->|Yes| Pick["Line up the claw and pick up the cube"]
    Pick --> Carry["Find a clear route to an unused slot"]
    Carry --> Drop["Release, flip twice and push"]
    Drop --> Count{"Four deliveries recorded?"}
    Count -->|No| Scan
    Count -->|Yes| Home["Return to home facing +X"]
```

The [main loop](playpen.ino) expects four different cube IDs. If the robot runs out of search positions or can't complete a delivery, it stops and reports where it got stuck.

</details>

### Locating the drive axle

We mounted the HuskyLens **11 cm ahead of the axle**. When the robot turns in place, the camera travels in a circle. We had to account for where the lens was each time it saw a tag.

[collectCornerSightings()](localization.ino) turns the robot in 20° increments and keeps the most centred usable view of each tag over one or two sweeps. For each possible starting position, `scoreFieldOrigin()` works out what the robot's initial heading would have been based on each tag. All three should give us about the same answer.

We try positions 10 cm apart, then narrow the spacing to 2 cm and finally 0.4 cm around the best fit. If a tag is missing or the root-mean-square heading error exceeds 2.5°, the robot stops. The 2.5° limit checks agreement between the three bearings. We still need to measure the axle position on the floor to check accuracy.

<details>
<summary>Wheel encoders and odometry</summary>

Once we have a starting position and heading, [updateOdometry()](odometry.ino) tracks the robot using the change in each encoder count. Our wheels are 8 cm in diameter, with 1,632.67 counts per revolution and 17.5 cm between wheel centres. We use *L* and *R* for the distance each wheel travelled in cm since the last reading. Reverse travel is negative.

- Axle midpoint travel in cm = (L + R) / 2
- Heading change in radians = (R − L) / 17.5

[moveWheels()](driving.ino) takes a distance for each wheel and a maximum speed in cm/s. It brakes each wheel at its target and reports a stall or timeout. The [wheel controller](motor_control.h) runs at 20 ms intervals with proportional and integral gains of 0.1 and 0.001 and zero derivative gain.

</details>

### Lining up the claw

In our [Milestone 3 tests](https://github.com/Reen06/TME441/blob/fa782549cf82d1ae8d1f6ea4c44ae7661c0c63a5/stages/Milestone%203/TESTING_LOG.md), we tried pushing the cube 3 cm to square it up. That worked at small angles. At about 45°, the corner of the cube caught on the ultrasonic sensor and the cube wouldn't turn.

For Milestone 4 we moved the robot sideways until the camera could see one face of the cube. [alignToSingleFace()](navigation.ino) makes 5 cm adjustments as needed and checks for three consecutive views with one face centred within ±2°. The [ultrasonic sensor](sensors.ino) handles the final approach and stops the robot 5.5 cm from the face.

At that point the camera is lined up, but the claw is still 7.5 cm to the left. [moveToGrabPosition()](claw.ino) backs up 16 cm to make room, checks the view, then shifts the robot 7.5 cm to the right. With two drive wheels, each sideways move takes a turn, a straight drive and a turn back. We check for one face again before lowering the claw and driving the last 16.5 cm.

<details>
<summary>Finding a cube and estimating its distance</summary>

We scan in 30° steps. If we don't see a cube we can pick up, [findNextBlock()](playpen.ino) starts at the nearest point on a 5 × 5 grid and works back and forth across the rows. The robot drives at most 16 cm per search step, checking sonar and the estimated distance to the tape.

[measureTag()](camera.ino) uses the tag's horizontal centre *u* and height *h*, both in pixels.

- Bearing in radians = atan((160 − u) / 250)
- Forward distance in cm = (3489 / h) − 3

We divide the forward distance by the cosine of the bearing to get the slant range. Check these camera constants against known distances if you change the tag size or camera.

The code rejects estimates over 300 cm. How far away we can actually see a cube depends on whether the camera can read its tag. If a cube appears to be outside the field, the robot can turn toward it and use a sonar reading within 50 cm to recheck its position. If we see two faces after backing up for a pickup, the robot can move 16 cm right and approach the cube again.

</details>

### Carrying a cube past the other three

The robot needs more room to turn with a cube in the claw. We allow 27 cm for the loaded robot to swing around the axle midpoint and another 9 cm around each mapped cube. That keeps the planned axle path at least **36 cm** from the centre of each obstacle on the map.

We keep the closest view of each cube and remove the one we're carrying from the map. [planCarryWaypoint()](return_area.ino) checks for a straight path first. If another cube is in the way, it searches an 11 × 11 grid and ranks routes by the distance travelled plus the straight-line distance left to go.

The robot moves up to 10 cm at a time, checking the camera and the next stretch of floor as it works toward y = 33 cm. It tries unused slots from left to right and checks the lane again after turning toward the return area. A cube the camera missed can still be in the way.

### Where to release the cube

For slot 1 we want the cube to pass through **(57, −12.5) cm** halfway through the final push. The robot faces south, so the claw sits 7.5 cm to the right of the axle midpoint on the drawing. That puts the axle at **x = 57 − 7.5 = 49.5 cm**.

We drive forward 20 cm on the last push, but we back up 5 cm during the second flip and estimate that the cube moves 2 cm away from us. It takes 7 cm just to close that gap. That leaves **13 cm of predicted cube travel**.

At release, the cube centre is 20 cm ahead of the axle. We estimate 2 cm of travel per flip, or 4 cm total. Halfway through the push, the cube has moved another 6.5 cm. Working back from the slot centre gives us the axle position at release.

**y = −12.5 + 20 + 4 + 6.5 = 18 cm**

That leaves very little room for error. [blockFitsReturnArea()](return_area.ino) allows half the diagonal of an 8 cm cube at both ends of the push in case the cube is turned. Subtract the 13 cm of travel from the 25 cm depth and we have 6 cm on either end for the cube. Half the diagonal takes up 5.66 cm of that, leaving just **3.4 mm** of calculated clearance. In a software test, changing the axle position from y = 18.0 to 18.4 cm made the check fail for all four slots. The actual clearance depends on how much the wheels slip and how far the cube moves on each flip.

After release we back up 9.5 cm. We kept the 2° counterclockwise correction from Milestone 3 because the robot drifted clockwise when it backed up. We flip the cube once, reverse another 20 cm, line up the ultrasonic sensor and approach until it reads 14.5 cm. We shift back to the claw, flip the cube again, push forward 20 cm and back away 7.5 cm.

After four deliveries, [returnToStart()](odometry.ino) drives back to **(0, 0) facing +X**. It checks the encoder estimate against tolerances of 3 cm and 3°.

## Clone and upload

```bash
git clone https://github.com/Reen06/tme441-milestone-4.git
cd tme441-milestone-4
```

1. Open [tme441-milestone-4.ino](tme441-milestone-4.ino) in Arduino IDE 2. Keep the cloned folder name so it matches the main sketch. The other tabs and local headers open alongside it.
2. In Boards Manager, install **Arduino AVR Boards** if missing and choose **Arduino Mega or Mega 2560** with the ATmega2560. The AVR core supplies EEPROM.
3. In Library Manager, install **Encoder** by Paul Stoffregen and **Servo** by Arduino if missing. Add [DFRobot HUSKYLENS 1.0.1](https://raw.githubusercontent.com/Reen06/TME441/fa782549cf82d1ae8d1f6ea4c44ae7661c0c63a5/stages/Milestone%202/reference/HUSKYLENSArduino/HUSKYLENS.zip) using **Sketch → Include Library → Add .ZIP Library**. This ZIP comes from the course archive. We didn't record which versions of Encoder and Servo we used.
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

These are the signal connections. Size the motor drivers and power supplies for your motors and tie the signal grounds together.

### Zeroing the claw

The claw has no position sensors. The Mega saves the last arm command and winch step count in EEPROM, so it can't tell if a gear slipped. Set zero again after a rebuild, a missed step or a power loss during a move.

1. Enter the menu with `pos`. Support the assembly and send `release` to detach the servo and de-energize the winch.
2. Confirm the closed arm lines up with the servo's closed position. Bring the assembly fully down using small downward nudges if needed. Avoid forcing the stepper gearbox.
3. With **both mechanisms physically down**, send `zero` and then `pos`. Check for 0% and 0 rev. If using `lock` instead, expect the servo to drive to its closed endpoint immediately.
4. Check a small move first, such as `open 10` and then `close`. Verify direction and available travel before trying `test arm` or `test assy`. Adjust [claw_settings.h](claw_settings.h) for your mechanism.

## Serial Monitor commands

For a quick check, send `pos` during the five-second countdown, then send `tags` with a cube in front of the camera. You'll get one frame with the learned ID, estimated range and sonar reading. Turn the cube and send `tags` again. The ID should stay the same.

Send one line at a time and wait for the response. The [parser](claw_calibration.ino) ignores case and trims the ends. Use single spaces and check your numbers before sending a move. A typo like `open oops` can close the arm because the parser reads the invalid number as zero.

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
3. **Test one pickup and both flips.** With a hand-placed cube, send `test grab`. For `flip test` use a clear floor with room to reverse, turn and drive forward. Mark the original top face and watch both flips. This test skips the field-boundary check during the second approach.
4. **Launch.** Mark the top of each cube and place all four inside the field. Leave room for the initial turn and keep all three corner signs visible during the sweep. Send `run` from the startup menu. Watch for `Corner tag acquired` three times, then `Corner bearing fit RMS`, `Picking up tag` and `Return area slot`.
5. **Check the outcome.** Count the cubes inside the return area and compare that with `Blocks removed`. Check the marked faces, measure the clearance to the tape and record where the axle actually stopped relative to home. Repeat from a different starting position and heading.

The robot counts a delivery when it finishes the motions. It has no grip sensor, so a missed pickup or a cube sliding instead of flipping can still give you a `Cleanup complete.` message.

### If a run ends early

| Last message or symptom | What to inspect |
| --- | --- |
| `Missing learned corner ID` | Check learned IDs, mounting height and whether the full sign fits in the camera frame. |
| `Could not centre on just one cube face` | Look for repeated IDs on different cubes, reflections or insufficient sidestep room. |
| `No valid ultrasonic echo` | Check the trigger/echo wiring and whether a flat face is in front of the sensor. |
| `Predicted block placement crosses the return-area tape` | Compare the axle estimate with a floor mark. Check the claw offset, flip travel and wheel calibration. |
| Search ends before four | Check all four IDs and the delivery count. A previously handled ID is skipped. |

### Other operating modes

The [main sketch](tme441-milestone-4.ino) uses `LOCALIZE_AT_START = true` and `ORGANIZE_BLOCKS = true` from [playpen_settings.h](playpen_settings.h). For a fixed start, disable localization and place the axle at home facing +X. Disabling organization selects nearest-edge delivery. For continuous stationary readings, set `CALIBRATION_MODE = true` in the sketch, choose `CALIBRATION_TAG_ID` and upload. Restore normal mode and upload again before driving.

## Team and source

[Reen06](https://github.com/Reen06) · [manheluw](https://github.com/manheluw) · [minhthuwu](https://github.com/minhthuwu) · [minhcong-uw](https://github.com/minhcong-uw)

Matthew Ford provided the TME 441 starter code and motor control library. This standalone sketch preserves the firmware from [the team's original project at `fa78254`](https://github.com/Reen06/TME441/tree/fa782549cf82d1ae8d1f6ea4c44ae7661c0c63a5/stages/Milestone%204/tme441-milestone-4).
