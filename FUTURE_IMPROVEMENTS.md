# Milestone 4 · Future improvements

The firmware on this branch matches the submission on [main](https://github.com/Reen06/tme441-milestone-4/tree/main). This document records proposed follow-up work. The observations below come from code review, geometry calculations and host-side tests with simulated inputs. Physical testing would be needed to assess changes on the robot.

## 1. Allow an operator to cancel manual motion

During an autonomous run, [`checkStop()`](tme441-milestone-4.ino) brakes the wheels when it sees serial input. The [calibration menu](claw_calibration.ino) runs with `program_running` set to false. A manual `flip test` can therefore continue through several wheel and claw movements while a stop request sits in the input queue.

**Proposed change.** Give manual movements a cancellation path that brakes the wheels, preserves the estimated claw position and returns control to the menu. Decide how the winch should support a suspended cube during a stop.

**Check.** Request a stop during backup, winch travel, sonar alignment and the final push. Record stopping time and verify that the next movement never starts automatically.

## 2. Validate numeric commands before moving

The [command parser](claw_calibration.ino) converts text to numbers without checking the entire argument. In a simulated test, `open oops` became a 0% target and closed the arm. A separate test confirmed that `arm 40` sets the default opening while `open 75` can still request 75%.

**Proposed change.** Validate each argument and its range before issuing a movement. Keep presets distinct from mechanical limits. Separate parsing from actuator control so malformed input can be tested without energizing the motors.

**Check.** Exercise missing numbers, extra arguments, nonnumeric text and out-of-range values. Invalid commands should leave the actuator targets and stored positions unchanged. Retain valid signed adjustments and the optional duration in `sync`.

## 3. Check placement margins before pickup

The [return planner](return_area.ino) predicts 13 cm of cube travel during the final push. To allow for rotation, it reserves half the diagonal of an 8 cm cube at each end. Centring that travel in a 25 cm strip leaves a small margin on each side.

$$
m = \frac{25 - 13}{2} - 4\sqrt{2} \approx 0.343\ \text{cm}
$$

The nominal south-facing release position passed for all four slots in simulation. Moving the estimated axle position 4 mm toward +Y caused all four checks to fail. This sensitivity comes from the model. Actual placement depends on wheel slip, heading and cube motion.

Changing `flip back cm` to zero also increases predicted push travel to 18 cm. The model then needs more than 25 cm of depth, regardless of which south-facing slot is selected.

**Proposed change.** Report the predicted margins before pickup and flag settings that leave no feasible placement. Keep the footprint check in place.

**Check.** Mark the release point on the floor. Measure axle position, cube travel per flip and final clearance to both tape edges over repeated deliveries.

## 4. Distinguish a sighting from a confirmed delivery

[`reserveReturnSlots()`](return_area.ino) can mark two slots occupied from one [camera observation](camera.ino). A cube estimate at (63, −12.5) cm reserves slots 1 and 2. That can be correct for a cube straddling the two slots, but an inaccurate estimate persists for the rest of the run.

**Proposed change.** Track tentative sightings separately from completed deliveries. Associate each observation with a cube ID and confirm it from another viewpoint before reserving slots permanently.

**Check.** Compare a noisy reading, a real cube between slots and repeated views of the same delivered cube. Compare the software delivery count with actual grasps, flips and final positions.

## 5. Measure memory use during replanning

The 11 × 11 [carry planner](return_area.ino) uses three local arrays. With 4-byte costs, 2-byte parent indices and 1-byte flags, they require about 847 bytes before other local variables. Entering the command menu during planning can keep those arrays on the stack. No stack overflow was observed in the host tests.

**Proposed check.** Measure peak stack use and remaining SRAM on the Mega during blocked routes, repeated replanning and a stop followed by calibration. Use those measurements to decide whether storage changes are warranted.

## Regression checks

Before changing the tuned motion sequence, record a reference run with the submitted firmware. Use the same floor, cube positions and starting pose for each comparison. Record the four cube IDs, grip and flip outcomes, clearance to the return tape, and final axle position and heading. Change one behavior at a time so any difference can be traced to a specific edit.
