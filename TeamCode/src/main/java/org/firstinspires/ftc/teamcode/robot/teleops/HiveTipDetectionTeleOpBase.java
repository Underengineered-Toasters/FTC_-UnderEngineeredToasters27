package org.firstinspires.ftc.teamcode.robot.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.robot.subsystems.Robot;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

/**
 * Aiming-only test. Odometry alone decides where the turret points, with or without the camera.
 * The turret stops only while the camera currently sees the targeted cell and reads it TIPPED.
 */
abstract class HiveTipDetectionTeleOpBase extends LinearOpMode {
    private static final double DRIVE_DEAD_BAND = 0.05;

    /** Tip history for one cell. The two cells of a hive tilt opposite ways, so keep them apart. */
    private static final class Cell {
        final int[] tagIds;
        final HiveTipDetector detector = new HiveTipDetector();
        HiveTipDetector.State lastKnown = HiveTipDetector.State.UNKNOWN;
        double tiltDeg = Double.NaN;

        Cell(int[] tagIds) { this.tagIds = tagIds; }

        void update(long now, VisionPortal.CameraState camera, List<AprilTagDetection> fresh) {
            AprilTagDetection tag = AprilTagVision.findInGroup(fresh, tagIds);
            HiveTipDetector.Sample sample = tag == null ? null : new HiveTipDetector.Sample(
                    tag.ftcPose.pitch, tag.ftcPose.roll, tag.ftcPose.yaw,
                    tag.frameAcquisitionNanoTime);
            HiveTipDetector.State state = detector.update(now,
                    camera == VisionPortal.CameraState.STREAMING,
                    camera == VisionPortal.CameraState.ERROR,
                    fresh != null, sample).state;
            // The detector forgets on a stale frame or camera dropout; the last check still stands.
            if (state != HiveTipDetector.State.UNKNOWN) lastKnown = state;
            if (sample != null) tiltDeg = HiveTipDetector.tilt(sample);
        }
    }

    /** Tags on the cell nearest the audience. */
    protected abstract int[] audienceTagIds();
    /** Tags on the cell farthest from the audience. */
    protected abstract int[] scoringTagIds();
    protected abstract double hiveX();
    protected abstract String allianceName();

    @Override public final void runOpMode() {
        Robot robot = new Robot();
        robot.init(hardwareMap, telemetry);
        robot.initOdometry(hardwareMap);
        FtcDashboard dashboard = FtcDashboard.getInstance();
        boolean streamStarted = robot.vision.getCameraSource() != null;
        if (streamStarted) {
            dashboard.startCameraStream(robot.vision.getCameraSource(), 15);
        }
        Cell audienceCell = new Cell(audienceTagIds());
        Cell scoringCell = new Cell(scoringTagIds());

        telemetry.addLine(allianceName() + " hive aim test");
        telemetry.addLine("Blue".equalsIgnoreCase(allianceName())
                ? "Start in the far blue-wall corner, intake facing the audience, turret forward."
                : "Start in the far red-wall corner, intake facing the audience, turret forward.");
        telemetry.addLine("Drive: Gamepad 1 sticks. X resets odometry X/Y. B resets X/Y and heading.");
        telemetry.addLine("The turret moves as soon as you press start.");
        telemetry.addData("Turret", robot.turretSystem.isAvailable() ? "ready" : "motor 'turret' not found");
        telemetry.addData("Odometry", robot.isOdometryReady() ? "ready" : "'pinpoint' not found; no aiming");
        telemetry.update();
        waitForStart();
        // Discard any nudge between init and start.
        if (opModeIsActive()) resetToStart(robot);

        boolean previousX = false;
        boolean previousB = false;
        while (opModeIsActive()) {
            double forward = deadBand(-gamepad1.left_stick_y);
            double strafe = deadBand(gamepad1.left_stick_x);
            double turn = deadBand(gamepad1.right_stick_x);
            robot.drive(forward, strafe, turn);

            if (gamepad1.x && !previousX) {
                double[] start = startPose();
                robot.setPose(start[0], start[1], robot.getHeadingRadians());
            }
            previousX = gamepad1.x;
            if (gamepad1.b && !previousB) resetToStart(robot);
            previousB = gamepad1.b;
            robot.update();

            long now = System.nanoTime();
            VisionPortal.CameraState camera = robot.vision.getCameraState();
            List<AprilTagDetection> fresh = robot.vision.getFreshDetections();
            audienceCell.update(now, camera, fresh);
            scoringCell.update(now, camera, fresh);

            double x = robot.getFieldX();
            double y = robot.getFieldY();
            double heading = robot.getHeadingRadians();
            boolean audience = HiveTurretAim.targetsAudienceCell(y);
            Cell cell = audience ? audienceCell : scoringCell;
            double hiveX = hiveX();
            double hiveY = audience ? HiveTurretAim.AUDIENCE_CELL_Y : HiveTurretAim.SCORING_CELL_Y;
            double[] pivot = HiveTurretAim.pivot(x, y);
            double hiveDirection = HiveTurretAim.robotRelativeDeg(pivot, hiveX, hiveY, heading);
            double turretTarget = HiveTurretAim.turretTargetDeg(hiveDirection);
            int ticks = robot.turretSystem.getCurrentPosition();
            double turretAngle = HiveTurretAim.turretAngleDeg(ticks);

            AprilTagDetection tag = robot.vision.findTagInGroup(cell.tagIds);
            // A remembered TIPPED reading must not block aiming once the tag is out of view.
            boolean tipped = tag != null && cell.lastKnown == HiveTipDetector.State.TIPPED;
            boolean aiming = robot.isOdometryReady() && !tipped;
            double power = aiming ? HiveTurretAim.power(turretTarget, turretAngle) : 0.0;
            robot.turretSystem.setPower(power);

            if (robot.turretSystem.getFault() != null) {
                telemetry.addData("TURRET STOPPED", robot.turretSystem.getFault());
            }
            telemetry.addData("Aiming", !robot.isOdometryReady() ? "OFF: no odometry"
                    : tipped ? "OFF: hive tipped" : power == 0.0 ? "ON TARGET" : "MOVING");
            telemetry.addData("Hive last check", "%s (last tilt %.1f deg)", cell.lastKnown, cell.tiltDeg);
            telemetry.addData("Target", "%s %s cell at %.1f / %.1f in", allianceName(),
                    audience ? "audience" : "scoring", hiveX, hiveY);
            telemetry.addData("Odometry X / Y", "%.1f / %.1f in", x, y);
            telemetry.addData("Heading (CCW from +X)", "%.1f deg", Math.toDegrees(heading));
            telemetry.addData("Turret pivot X / Y", "%.1f / %.1f in", pivot[0], pivot[1]);
            telemetry.addData("Turret target / actual", "%.1f / %.1f deg", turretTarget, turretAngle);
            telemetry.addData("Turret ticks / power", "%d / %.2f", ticks, power);
            telemetry.addData("Camera", robot.vision.getCameraStatus());
            // Every detection, including other cells and the opponent's, to diagnose the camera.
            StringBuilder seen = new StringBuilder();
            for (AprilTagDetection detection : robot.getAprilTagDetections()) {
                seen.append('[').append(AprilTagTargets.nameOf(detection)).append(']');
            }
            telemetry.addData("All tags seen", seen.length() == 0 ? "none" : seen.toString());
            if (tag == null) {
                telemetry.addData("Hive tag", "not visible");
            } else {
                telemetry.addData("Hive tag", AprilTagTargets.nameOf(tag));
                telemetry.addData("Camera bearing / range", "%.1f deg / %.1f in",
                        tag.ftcPose.bearing, tag.ftcPose.range);
                telemetry.addData("Tag pitch / roll / yaw", "%.1f / %.1f / %.1f deg",
                        tag.ftcPose.pitch, tag.ftcPose.roll, tag.ftcPose.yaw);
            }
            telemetry.update();
            idle();
        }

        robot.drive(0, 0, 0);
        robot.turretSystem.stopTurret();
        if (streamStarted) dashboard.stopCameraStream();
        robot.close();
    }

    private double[] startPose() {
        return HiveTurretAim.startPose("Blue".equalsIgnoreCase(allianceName()));
    }

    private void resetToStart(Robot robot) {
        double[] start = startPose();
        robot.setPose(start[0], start[1], start[2]);
    }

    private static double deadBand(double value) {
        return Math.abs(value) < DRIVE_DEAD_BAND ? 0.0 : value;
    }
}
