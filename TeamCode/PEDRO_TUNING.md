# Pedro drive and Pinpoint tuning

**Field result** — The 20-inch forward test traveled about 19.7 inches with no observed sideways drift. The last powered turn reached 87.5° after the drift guard triggered. Both runs used earlier pod offsets. **The current offsets still need a repeat spin and powered drive check.**

## Current settings

| Setting | Value | Where to tune |
|---|---|---|
| Drive motor mode | `RUN_WITHOUT_ENCODER` | [Constants.java](src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java) |
| Motor power change threshold | `0.0` | `drivetrainConfig.powerThreshold` |
| Coast feedforward gain | `0.010978350889324107` | `foresightConfig.coast` |
| Path speed limit | 30 in/s | [PedroAutonomousBase.drive()](src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/PedroAutonomousBase.java) |
| Path acceleration limit | `Double.POSITIVE_INFINITY` for each drive leg | `drive()` overrides the default 66.88 in/s² for that path |
| Pinpoint hardware and pod model | `pinpoint`, goBILDA 4-Bar | `Constants.localizerConfig` |
| X pod | `REVERSED`, **−2.4569 in** | `xPodDirection`, `xPodOffset` |
| Y pod | `FORWARD`, **−5.7622 in** | `yPodDirection`, `yPodOffset` |

## Orientation and wiring

Use the intake-facing side as the robot's front. At **0°**, forward increases field X, left increases field Y, and a counterclockwise turn increases heading. At **90°**, forward increases field Y. Always check the starting heading before interpreting X and Y.

| Pedro motor | Hardware name | Direction |
|---|---|---|
| Front left | `frontleft` | `REVERSE` |
| Front right | `frontright` | `FORWARD` |
| Back left | `backleft` | `REVERSE` |
| Back right | `backright` | `FORWARD` |

The original positive forward command moved the robot backward. The off-course guard recorded ΔX = −1.1 in and ΔY = −0.1 in. Reversing all four Pedro motor directions produced the 19.7-inch forward run. [Robot.initDriveAndOdometry()](src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Robot.java) still sets the opposite directions for its own callers. Verify those controls independently.

The team swapped the two Pinpoint pod plugs after forward motion primarily changed Y. Verify the wiring and encoder signs before adjusting offsets.

- **X port** — the forward-measuring wheel. Its offset is the sideways distance from the rotation center to the wheel. Left is positive.
- **Y port** — the strafe-measuring wheel. Its offset is the fore/aft distance from the rotation center to the wheel. Forward is positive.

The manual [Odometry Calibration Drive](src/main/java/org/firstinspires/ftc/teamcode/pedro/OdometryCalibrationDrive.java) maps forward to `left_stick_y`, strafe to `-left_stick_x` and turn to `right_stick_x`. Up on the left stick sends negative forward power. The speed multiplier is 0.75, or 0.35 with the left bumper held. Autonomous commands bypass the joystick mapping.

## Why the robot started moving

The original test stayed 20 inches from the target until the four-second timeout. Pedro requested about 0.0063 power while the SDK reported about 0.000083. The original 0.01 motor cache threshold could suppress that small change. With the threshold set to zero, Pedro still requested only about 0.014.

The acceleration limit calculated a small speed increase from the measured speed on every loop. While the robot stayed still, that calculation kept starting from zero. The following estimates reproduce the straight-line launch in the controller replay.

| Configuration | Initial target speed | Estimated forward power |
|---|---:|---:|
| Original limit, 19 ms loop | 66.88 × 0.019 ≈ 1.27 in/s | 1.27 × 0.01097835 ≈ 1.4% |
| Current 20-inch test, path speed capped at 30 in/s | 30 in/s | 30 × 0.01097835 ≈ 32.9% |

The 32.9% figure is a launch estimate. Short legs, curves, heading corrections and braking can produce different wheel powers. The manual readings of −0.2889 and −0.35 showed motion under the earlier motor mapping. The latter was the slow-mode limit. The minimum power needed to start moving is still unmeasured.

## Pinpoint calibration history

Offsets and displacement are in inches. The manual spins started from a reset pose. The earlier 90° and 180° entries use intended angles. The 181.90° entry uses the measured heading.

| X offset | Y offset | Test | Reported displacement (ΔX, ΔY) | Drift |
|---:|---:|---|---:|---:|
| 1.0 | 5.9 | Manual 90° CCW | +0.348, −10.256 | 10.26 |
| 5.9 | 1.0 | Manual 90° CCW | +0.067, −1.096 | 1.10 |
| 5.9 | 1.0 | Powered 90° CCW | +0.148, −2.206 | 2.21 |
| 5.9 | 1.0 | Manual 180° CCW | +2.464, +1.251 | 2.76 |
| 5.2745 | −0.232 | Manual 181.90° CCW | +10.801, +15.642 | 19.01 |
| −2.4569 | −5.7622 | Estimated from the 181.90° trial | Pending | Pending |

The powered turn started at (83.2821, 127.4863, 0°). The guard triggered at 85.4° with displayed drift of 2.0 inches. The final pose was (83.43, 125.28, 87.5°). The team observed no obvious sideways movement. The guard uses the estimated position, so record both physical and reported drift.

### How the latest offsets were estimated

For a centered spin from a zero pose, use the signed final displacement and the measured counterclockwise heading change θ. The residual displacement is the rotation of the mounting error vector (Y pod error, X pod error) minus that original vector. Solving for the two offsets gives

```text
k = cot(θ / 2) = cot(90.95°) ≈ −0.016582
new X pod offset = old X pod offset − (ΔY + k × ΔX) / 2 ≈ −2.4569 in
new Y pod offset = old Y pod offset − (ΔX − k × ΔY) / 2 ≈ −5.7622 in
```

At exactly 180°, k is zero. The new estimates place the forward-measuring pod about 2.46 inches right of center and the strafe pod about 5.76 inches behind center. Check those distances against the hardware and repeat the centered spin in both directions before powered testing. A sliding center, lifted pod or incorrect encoder sign can skew the estimate.

## Field verification

1. **Check the axes.** Run [Pedro Odometry Test](src/main/java/org/firstinspires/ftc/teamcode/testing/PedroOdometryTest.java) under Testing. Keep the robot still during INIT and confirm Pinpoint is READY. Press A to zero the pose before each move. Push forward 10 inches and expect X ≈ +10. Reset and push left 10 inches and expect Y ≈ +10. The other axis and heading should stay near zero.
2. **Check the offsets.** Mark the robot center on the floor. Reset and rotate about that mark through 90°, then reset and repeat through 180°. Repeat in both directions. Record the actual heading, signed X and Y, and drift `sqrt(ΔX² + ΔY²)`. Compare repeat trials before changing a value.
3. **Check powered movement.** Choose [Pedro Drive Test](src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/PedroDriveTest.java) under Calibration. Select one check with gamepad 1 during INIT, confirm the selection and press START. This drive-only OpMode uses a 0° start and a four-second timeout.

| D-pad | Test | Expected result |
|---|---|---|
| Up (default) | Forward 20 in | ΔX ≈ +20, ΔY ≈ 0 |
| Right | Strafe right 20 in | ΔX ≈ 0, ΔY ≈ −20 |
| Left | Turn 90° counterclockwise | Heading ≈ +90°, center stays in place |

The turn starts at 0.33 power, tapers over the last 20° with a 0.12 minimum, and commands a stop at 88°. The drive test also stops for wrong-way travel, insufficient progress or excessive drift. The turn drift limit is 2 inches. Record the stop message and final pose separately because the robot can coast after the stop command.

**Competition setup.** Blue One and Red One start at 90°. Blue Two and Red Two start at 270°. All four use their complete routes and configured mechanisms. Use the calibration OpMode for isolated drive checks.

### Record the next run

| Battery (V) | Test | Actual movement | ΔX (in) | ΔY (in) | Final heading | Stop message |
|---|---|---|---:|---:|---:|---|
| | | | | | | |
