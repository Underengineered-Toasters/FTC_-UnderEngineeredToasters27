package org.firstinspires.ftc.teamcode.robot;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.messages.KinematicsModel;

@Config
@TeleOp(name = "Dual Shooter Odometry Test", group = "Testing")
@SuppressWarnings("unused") // FTC discovers OpModes through their annotations.
public class DualShooterTestTeleOp extends LinearOpMode {
    private static final double TRIGGER_DEADBAND = 0.05;

    public static double START_X_INCHES = 9.0;
    public static double START_Y_INCHES = 9.0;
    public static double START_HEADING_RADIANS = -Math.PI / 2.0;
    public static double TARGET_X_INCHES = 83.5;
    public static double TARGET_Y_INCHES = 133.7;



    public static int BURST_BALL_COUNT = 3;
    public static double FEED_PULSE_SECONDS = 0.20;
    public static double READY_TOLERANCE_RPM = 80.0;
    public static double READY_TIMEOUT_SECONDS = 4.0;

    private enum BurstState {
        IDLE,
        SPINUP,
        FEEDING,
        RECOVERING
    }

    @Override
    public void runOpMode() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        Robot robot = new Robot();
        robot.initDriveAndOdometry(hardwareMap);
        robot.initMatchLoader(hardwareMap);
        boolean feederAvailable = robot.matchLoaderServo != null;

        DualShooterSubsystem shooter =
                new DualShooterSubsystem(hardwareMap, "leftShooter", "rightShooter");

        // The driver should place the robot at a measured field position before starting.
        // X/Y odometry is seeded from the current-pose Dashboard values below.
        robot.setPose(START_X_INCHES, START_Y_INCHES, START_HEADING_RADIANS);
        boolean previousBurstButton = false;
        boolean previousCancelButton = false;

        BurstState burstState = BurstState.IDLE;
        ElapsedTime burstTimer = new ElapsedTime();
        double burstTargetRPM = 0.0;
        int burstBallsRemaining = 0;
        String burstStatus = "Idle";

        telemetry.addLine("Dual shooter + odometry burst test");
        telemetry.addLine("Set START_X/Y and TARGET_X/Y in Dashboard before start");
        telemetry.addLine("Right trigger: manual RPM; release triggers: odometry RPM");
        telemetry.addLine("Drive: left stick; turn: right stick");
        telemetry.addLine("Hold A to start a burst at the selected RPM; B cancels");
        telemetry.addLine("Release both triggers to stop shooter after a burst");
        telemetry.addData("Feeder", feederAvailable ? "matchLoader ready" : "matchLoader NOT FOUND");
        telemetry.addData("IMU", robot.isImuReady() ? robot.getImuName() : "NOT FOUND");
        telemetry.update();

        try {
            while (!isStarted() && !isStopRequested()) {
                telemetry.addData("Start pose", "(%.1f, %.1f, %.1f deg)",
                        START_X_INCHES,
                        START_Y_INCHES,
                        Math.toDegrees(START_HEADING_RADIANS));
                telemetry.addData("Hive target", "(%.1f, %.1f)",
                        TARGET_X_INCHES, TARGET_Y_INCHES);
                telemetry.addData("IMU", robot.isImuReady() ? robot.getImuName() : "NOT FOUND");
                telemetry.addLine("Set pose and target in Dashboard, then press START");
                telemetry.update();
                idle();
            }

            waitForStart();

            while (opModeIsActive()) {
                double drive = -gamepad1.left_stick_y;
                double strafe = gamepad1.left_stick_x;
                double turn = -gamepad1.right_stick_x;
                robot.drive(drive, strafe, turn);
                robot.updateOdometry();

                Vector2d hivePosition = new Vector2d(TARGET_X_INCHES, TARGET_Y_INCHES);
                Vector2d shooterPosition = new Vector2d(robot.getFieldX(), robot.getFieldY());
                double shooterDistanceInches = shooterPosition.minus(hivePosition).norm();
                KinematicsModel liveModel = new KinematicsModel(
                        shooterPosition,
                        hivePosition,
                        DualShooterKinematics.TARGET_HIVE_HEIGHT_INCHES,
                        DualShooterKinematics.SHOOTER_HEIGHT_INCHES,
                        DualShooterKinematics.LAUNCH_ANGLE_DEG,
                        0.0
                );
                double rawCalculatedRPM = DualShooterKinematics.getUncalibratedTargetRPM(liveModel);

                double maxWheelRPM = DualShooterSubsystem.MAX_MOTOR_RPM
                        * DualShooterSubsystem.GEAR_RATIO_WHEEL_OVER_MOTOR;
                double manualRequestedRPM = maxWheelRPM * gamepad1.right_trigger;

                // Default to the physics-derived RPM. Hold right trigger to manually sweep speed.
                double requestedRPM = gamepad1.right_trigger > TRIGGER_DEADBAND
                        ? manualRequestedRPM
                        : DualShooterKinematics.getTargetRPM(liveModel);
                String controlMode = gamepad1.right_trigger > TRIGGER_DEADBAND
                        ? "Manual RPM override"
                        : "Odometry + calibrated kinematics";

                boolean burstButton = gamepad1.a;
                boolean cancelButton = gamepad1.b;
                if (burstButton && !previousBurstButton && burstState == BurstState.IDLE) {
                    if (!feederAvailable) {
                        burstStatus = "Cannot start: matchLoader not configured";
                    } else if (requestedRPM <= 0.0) {
                        burstStatus = "Select RPM with a trigger first";
                    } else if (BURST_BALL_COUNT <= 0) {
                        burstStatus = "Set burst count above zero";
                    } else {
                        burstTargetRPM = requestedRPM;
                        burstBallsRemaining = BURST_BALL_COUNT;
                        burstState = BurstState.SPINUP;
                        burstStatus = "Waiting for shooter speed";
                        burstTimer.reset();
                    }
                }

                if (cancelButton && !previousCancelButton && burstState != BurstState.IDLE) {
                    robot.setMatchLoaderDown(false);
                    burstState = BurstState.IDLE;
                    burstBallsRemaining = 0;
                    burstStatus = "Canceled";
                }
                previousBurstButton = burstButton;
                previousCancelButton = cancelButton;

                boolean burstActive = burstState != BurstState.IDLE;
                double targetRPM = burstActive ? burstTargetRPM : requestedRPM;
                if (burstActive) {
                    controlMode = "Burst (RPM held)";
                }

                shooter.setTargetRPM(targetRPM);
                shooter.update();

                boolean shooterReady = shooter.isReadyToShoot(READY_TOLERANCE_RPM);
                switch (burstState) {
                    case SPINUP:
                    case RECOVERING:
                        robot.setMatchLoaderDown(false);
                        if (shooterReady) {
                            robot.setMatchLoaderDown(true);
                            if (robot.getMatchLoaderPosition()
                                    < Robot.MATCH_LOADER_DOWN_110 - 0.001) {
                                burstState = BurstState.IDLE;
                                burstBallsRemaining = 0;
                                burstStatus = "Feed blocked by limit switch";
                            } else {
                                burstState = BurstState.FEEDING;
                                burstStatus = "Feeding ball";
                                burstTimer.reset();
                            }
                        } else if (burstTimer.seconds() >= READY_TIMEOUT_SECONDS) {
                            robot.setMatchLoaderDown(false);
                            burstState = BurstState.IDLE;
                            burstBallsRemaining = 0;
                            burstStatus = "Aborted: shooter did not reach speed";
                        }
                        break;

                    case FEEDING:
                        if (burstTimer.seconds() >= Math.max(0.05, FEED_PULSE_SECONDS)) {
                            robot.setMatchLoaderDown(false);
                            burstBallsRemaining--;
                            if (burstBallsRemaining <= 0) {
                                burstState = BurstState.IDLE;
                                burstStatus = "Burst complete";
                            } else {
                                burstState = BurstState.RECOVERING;
                                burstStatus = "Waiting for RPM recovery";
                                burstTimer.reset();
                            }
                        }
                        break;

                    case IDLE:
                    default:
                        robot.setMatchLoaderDown(false);
                        break;
                }

                telemetry.addData("Odometry X", "%.1f in", robot.getFieldX());
                telemetry.addData("Odometry Y", "%.1f in", robot.getFieldY());
                telemetry.addData("Odometry heading", "%.1f deg",
                        Math.toDegrees(robot.getHeadingRadians()));
                telemetry.addData("Hive target", "(%.1f, %.1f)", TARGET_X_INCHES, TARGET_Y_INCHES);
                telemetry.addData("Shooter-to-hive distance", "%.1f in", shooterDistanceInches);
                telemetry.addData("Raw calculated RPM", "%.0f RPM", rawCalculatedRPM);
                telemetry.addData("RPM calibration multiplier", "%.2f",
                        DualShooterKinematics.RPM_CALIBRATION_MULTIPLIER);
                telemetry.addData("Mode", controlMode);
                telemetry.addData("Burst", "%s (%d left)", burstStatus, burstBallsRemaining);
                telemetry.addData("Feeder position", "%.2f", robot.getMatchLoaderPosition());
                telemetry.addData("Target speed", "%.0f RPM", shooter.getTargetWheelRPM());
                telemetry.addData("Measured speed", "%.0f RPM", shooter.getCurrentWheelRPM());
                telemetry.addData("Master speed", "%.0f RPM", shooter.getMasterWheelRPM());
                telemetry.addData("Follower speed", "%.0f RPM", shooter.getFollowerWheelRPM());
                telemetry.addData("kF", "%.7f", DualShooterSubsystem.kF);
                telemetry.addData("kP", "%.7f", DualShooterSubsystem.kP);
                telemetry.addData("kI", "%.7f", DualShooterSubsystem.kI);
                telemetry.addData("kD", "%.7f", DualShooterSubsystem.kD);
                telemetry.addData("Master power", "%.3f", shooter.getMasterPower());
                telemetry.addData("Follower power", "%.3f", shooter.getFollowerPower());
                telemetry.addData("Ready", shooterReady ? "YES" : "NO");
                telemetry.update();

                if (dashboard != null) {
                    TelemetryPacket packet = new TelemetryPacket();
                    packet.put("targetRPM", shooter.getTargetWheelRPM());
                    packet.put("averageRPM", shooter.getCurrentWheelRPM());
                    packet.put("masterRPM", shooter.getMasterWheelRPM());
                    packet.put("followerRPM", shooter.getFollowerWheelRPM());
                    packet.put("masterPower", shooter.getMasterPower());
                    packet.put("followerPower", shooter.getFollowerPower());
                    packet.put("burstStatus", burstStatus);
                    packet.put("burstBallsRemaining", burstBallsRemaining);
                    packet.put("shooterToHiveDistance", shooterDistanceInches);
                    packet.put("rawCalculatedRPM", rawCalculatedRPM);
                    packet.put("rpmCalibrationMultiplier",
                            DualShooterKinematics.RPM_CALIBRATION_MULTIPLIER);
                    packet.put("rpmMode", controlMode);
                    packet.put("kF", DualShooterSubsystem.kF);
                    packet.put("kP", DualShooterSubsystem.kP);
                    packet.put("kI", DualShooterSubsystem.kI);
                    packet.put("kD", DualShooterSubsystem.kD);
                    dashboard.sendTelemetryPacket(packet);
                }

                idle();
            }
        } finally {
            robot.setMatchLoaderDown(false);
            shooter.stop();
            robot.drive(0.0, 0.0, 0.0);
        }
    }


}
