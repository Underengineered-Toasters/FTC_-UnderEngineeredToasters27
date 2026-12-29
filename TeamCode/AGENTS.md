# TeamCode

## Purpose
Team OpModes, camera alignment, hardware subsystems and Road Runner routes.

## Ownership
Team programming owns production code and its physical calibration.

## Local Contracts
- FTC SDK 12 uses separate AprilTagSingleDetection and AprilTagClusterDetection types. Use AprilTagTargets for identity/name access through the base type.
- AprilTagVision uses the SDK current-game library. BIOBUZZ clusters are Red Scoring 30-33, Red Audience 34-37, Blue Audience 38-41, Blue Scoring 42-45. Do not register these as individual tags.
- ID lookup for BIOBUZZ returns the containing cluster pose; it does not prove that particular member tag was visible. Poses are relative to moving targets, not absolute field locations.
- SDK migration preserves main's hardware controls and existing route timing. AprilTagAutonomous targets Red Audience then Red Scoring using corrected SDK identities.
- Alliance TeleOps retain main's static turret behavior; SDK compatibility alone does not enable their commented-out alignment.

- Legacy tank-drive and timed autonomous programs live in `old`. They are archival only; active robot, tuning, and autonomous code uses mecanum drive.

## Work Guidance
Keep camera API migrations separate from shooter, intake, and drive tuning. Verify physical aiming after deployment.
- Pedro autonomous procedures use the goBILDA Pinpoint localizer configured as `pinpoint`; its 4-bar pod type and mounting offsets must match the physical device before field X/Y coordinates can be trusted.
- Pedro AutoTune discovers the four routines registered in `pedro/Tuning.java`: Mecanum, Pinpoint, Foresight, and follower Tests. Keep their procedure classes in `pedro/procedures` and the tuning library aligned with Quickstart.
- `AprilTagFieldLocalization` reserves `Webcam 2` for field-pose estimates, leaving `Webcam 1` for pollen detection. It requires lens intrinsics at its selected resolution and the camera's measured robot-relative pose; it displays an SDK pose estimate and does not overwrite Pinpoint localization.
- Tune `ShooterSubsystem` PIDF gains live through FTC Dashboard's `@Config` fields; copy tuned values back into source because dashboard edits reset when the app restarts.
- `DualShooterTestTeleOp` starts a burst with gamepad A and cancels with B. It pulses the `matchLoader` servo only when both shooter motors reach the configured RPM tolerance, then waits for recovery before the next ball. Tune burst count, feed pulse duration, RPM tolerance, and readiness timeout through its Dashboard `@Config` fields.
- `DualShooterTestTeleOp` uses the centered IMU as the robot pose origin and projects the shooter's 3.6-inch offset on the side opposite the intake-facing direction along the robot heading. Its default corner start assumes an 18-inch robot flush against the lower and left field boundaries, placing its center at (9,9) facing the lower wall; the shooter point is then at (9,12.6), toward the upper hive. Update those assumptions if the starting pose or mounting changes.

- Pedro autonomous routines (`pedro/procedures`) shoot through `PedroAutonomousBase.shoot()`: the robot stops, the turret aims at the nearest HIVE (field center X, 18.57 in from each edge), the shooter spins to `DualShooterSubsystem.DISTANCE_RPM_TABLE` RPM from odometry distance, and intake + transfer run for a fixed time once speed, aim and an UPRIGHT `HiveTipDetector` reading agree or the timeout passes. A confirmed TIPPED HIVE skips the feed. Turret ticks/degree, direction and zero heading in `AutoMechanisms` are assumptions until measured; the turret must sit at zero when the OpMode initializes.
- `HiveTipDetectionTeleOpBase` aims the turret from Pinpoint odometry only (`HiveTurretAim`); the camera only blocks motion while it currently sees the targeted cell and reads it TIPPED; an unseen tag never blocks aiming. Odometry (0,0) means the robot is flush in the red-side audience corner. Red hive X is 59.25, blue 84.25. Measured: 711 turret ticks/rev, positive power turns the turret left. The 16 x 13.5 in robot's turret pivot sits above the IMU, 12 in behind the front; Pinpoint offsets are assumed measured from there. The 30 degree tip threshold is unverified on the field.
- `Robot.initOdometry()` is opt-in; do not call it in OpModes that create a Pedro `Follower`.

## Verification
Run `./gradlew assembleDebug test`. Build coverage includes existing autonomous and Road Runner sources.

## Child DOX Index
- `src/test/`: JVM target-selection regression tests.
- `old`: retained tank-drive and timed autonomous OpModes.
