package org.firstinspires.ftc.teamcode.robot.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.subsystems.Robot;

import java.util.List;

/** Aiming-only test. Camera yaw drives turret power, and encoder ticks report turret motion. */
abstract class HiveTipDetectionTeleOpBase extends LinearOpMode {
    private static final double KP = 0.012;
    private static final double MAX_POWER = 0.30;
    private static final double MIN_POWER = 0.08;
    private static final double AIM_TOLERANCE_DEGREES = 2.0;
    private static final double CAMERA_ODOMETRY_AGREEMENT_DEGREES = 12.0;
    private static final double COUNTS_PER_MOTOR_REV = 28.0;
    private static final double SHOOTER_OFFSET_X_INCHES = 9.0;
    private static final double SHOOTER_OFFSET_Y_INCHES = 9.0;
    private static final double TURRET_GEAR_RATIO = 110.0 / 20.0;
    private static final double DRIVE_DEAD_BAND = 0.05;

    protected abstract int[] allianceHiveTagIds();
    protected abstract String allianceName();

    @Override public final void runOpMode() {
        Robot robot = new Robot();
        robot.init(hardwareMap, telemetry);
        Follower odometry = Constants.create(hardwareMap);
        odometry.setPose(new Pose(0, 0, 0));
        odometry.update();
        FtcDashboard dashboard = FtcDashboard.getInstance();
        boolean streamStarted = robot.vision.getCameraSource() != null;
        if (streamStarted) {
            dashboard.startCameraStream(robot.vision.getCameraSource(), 15);
        }
        DcMotor turret = hardwareMap.tryGet(DcMotor.class, "turret");
        if (turret != null) {
            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        telemetry.addLine(allianceName() + " hive aim test");
        telemetry.addLine("Drive: Gamepad 1 left stick moves, right stick turns. B resets odometry.");
        telemetry.addLine("Turret forward position is zero. Aim starts automatically when hive tags are seen.");
        telemetry.addData("Turret", turret == null ? "motor 'turret' not found" : "ready");
        telemetry.update();
        waitForStart();

        boolean previousReset = false;
        while (opModeIsActive()) {
            double forward = deadBand(-gamepad1.left_stick_y);
            double strafe = deadBand(gamepad1.left_stick_x);
            double turn = deadBand(gamepad1.right_stick_x);
            robot.drive(forward, strafe, turn);

            boolean resetPressed = gamepad1.b;
            if (resetPressed && !previousReset) {
                odometry.setPose(new Pose(0, 0, 0));
            }
            previousReset = resetPressed;

            odometry.update();
            Pose robotPose = odometry.pose();
            List<AprilTagDetection> detections = robot.getAprilTagDetections();
            AprilTagDetection target = robot.vision.findTagInGroup(allianceHiveTagIds());
            double yaw = Double.NaN;
            double targetPower = 0.0;
            int ticks = turret == null ? 0 : turret.getCurrentPosition();
            double turretAngle = ticks * 360.0 / (COUNTS_PER_MOTOR_REV * TURRET_GEAR_RATIO);
            double targetAngle = Double.NaN;
            double angleError = Double.NaN;

            double headingRadians = robotPose.heading();
            double headingDegrees = Math.toDegrees(headingRadians);
            double shooterX = robotPose.x()
                    + SHOOTER_OFFSET_X_INCHES * Math.cos(headingRadians)
                    - SHOOTER_OFFSET_Y_INCHES * Math.sin(headingRadians);
            double shooterY = robotPose.y()
                    + SHOOTER_OFFSET_X_INCHES * Math.sin(headingRadians)
                    + SHOOTER_OFFSET_Y_INCHES * Math.cos(headingRadians);
            boolean nearHive = robotPose.y() < 44.42;
            double hiveX = allianceName().equals("Blue") ? 59.25 : 84.25;
            double hiveY = nearHive ? 53.42 : 90.57;
            double odometryFieldAngle = Math.toDegrees(Math.atan2(hiveY - shooterY, hiveX - shooterX));
            double odometryTurretTarget = normalizeDegrees(odometryFieldAngle - headingDegrees);
            double cameraFieldAngle = Double.NaN;
            double cameraOdometryError = Double.NaN;
            boolean sourcesAgree = false;

            if (target != null && target.ftcPose != null && turret != null) {
                yaw = target.ftcPose.bearing;
                // Bearing is treated as CCW-positive, matching Pedro's field heading.
                cameraFieldAngle = normalizeDegrees(headingDegrees + yaw);
                cameraOdometryError = normalizeDegrees(cameraFieldAngle - odometryFieldAngle);
                sourcesAgree = Math.abs(cameraOdometryError) <= CAMERA_ODOMETRY_AGREEMENT_DEGREES;
                if (sourcesAgree) {
                    targetAngle = odometryTurretTarget;
                    angleError = normalizeDegrees(targetAngle - turretAngle);
                    if (Math.abs(angleError) > AIM_TOLERANCE_DEGREES) {
                        targetPower = Math.copySign(
                                Math.min(MAX_POWER, Math.max(MIN_POWER, Math.abs(angleError) * KP)),
                                angleError);
                        turret.setPower(targetPower);
                    } else {
                        turret.setPower(0.0);
                    }
                } else {
                    turret.setPower(0.0);
                }
            } else if (turret != null) {
                turret.setPower(0.0);
            }

            telemetry.addData("Drive F/S/T", "%.2f / %.2f / %.2f", forward, strafe, turn);
            telemetry.addData("Alliance", allianceName());
            telemetry.addData("Odometry X", "%.1f in", robotPose.x());
            telemetry.addData("Odometry Y", "%.1f in", robotPose.y());
            telemetry.addData("Odometry heading (CCW from +X)", "%.1f deg", headingDegrees);
            telemetry.addData("Shooter pivot X / Y", "%.1f / %.1f in", shooterX, shooterY);
            telemetry.addData("Hive target X / Y", "%.1f / %.1f in", hiveX, hiveY);
            telemetry.addData("Odometry turret target", "%.1f deg", odometryTurretTarget);
            telemetry.addData("Camera", robot.vision.getCameraStatus());
            telemetry.addData("AprilTag detections", detections.size());
            telemetry.addData("Hive tag", target == null ? "not visible" : AprilTagTargets.nameOf(target));
            if (target != null && target.ftcPose != null) {
                telemetry.addData("Angle to hive from camera", "%.1f deg", yaw);
                telemetry.addData("Camera field angle", "%.1f deg", cameraFieldAngle);
                telemetry.addData("Camera vs odometry error", "%.1f deg", cameraOdometryError);
                telemetry.addData("Sources agree", sourcesAgree);
                telemetry.addData("Turret target angle", "%.1f deg", targetAngle);
                telemetry.addData("Turret angle error", "%.1f deg", angleError);
                telemetry.addData("Range to hive", "%.1f in", target.ftcPose.range);
            } else {
                telemetry.addData("Angle to hive from camera", "no tag visible");
            }
            if (turret != null) {
                telemetry.addData("Turret encoder ticks", ticks);
                telemetry.addData("Turret angle from init", "%.1f deg", turretAngle);
                telemetry.addData("Turret power", "%.2f", targetPower);
            }
            telemetry.update();
            idle();
        }

        robot.drive(0, 0, 0);
        if (turret != null) turret.setPower(0.0);
        odometry.stop();
        if (streamStarted) dashboard.stopCameraStream();
        robot.close();
    }

    private static double deadBand(double value) {
        return Math.abs(value) < DRIVE_DEAD_BAND ? 0.0 : value;
    }

    private static double normalizeDegrees(double degrees) {
        return ((degrees + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }
}
