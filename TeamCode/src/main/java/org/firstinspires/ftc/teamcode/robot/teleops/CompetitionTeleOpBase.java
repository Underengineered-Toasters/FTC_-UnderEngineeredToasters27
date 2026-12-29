package org.firstinspires.ftc.teamcode.robot.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.robot.subsystems.Loader;
import org.firstinspires.ftc.teamcode.robot.subsystems.Robot;

/** Shared two-controller competition mapping; only Red/Blue subclasses are selectable. */
public abstract class CompetitionTeleOpBase extends LinearOpMode {
    private static final double DEAD_BAND = .05, RPM_STEP = 100, HOLD_KP = .001, HOLD_MAX = .20;
    private final Robot robot = new Robot();
    private boolean ramp, loaderActive, auto, reversed, prevA, prevB, prevX1, prevY1, prevLoaderB2, prevY2, prevUp, prevDown;
    private double targetRpm = 2800;
    private int turretHold;
    private boolean tracking = true, prevX2;
    protected abstract String alliance();

    @Override public final void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot.init(hardwareMap, telemetry); robot.initOdometry(hardwareMap); turretHold = robot.turretSystem.getCurrentPosition();
        telemetry.addLine(alliance() + " competition controls ready");
        telemetry.addLine("Drive build: FL FWD, FR REV, BL REV, BR FWD + stick remap v2"); // proves which code is deployed
        telemetry.update(); waitForStart();
        resetToStart();
        while (opModeIsActive()) {
            //corrected the function. if issue check wiring
            double turn = dead(gamepad1.right_stick_x);
            double strafe = dead(gamepad1.left_stick_x);
            double forward = dead(-gamepad1.left_stick_y);
            robot.drive(forward, strafe, turn);
            telemetry.addData("Drive", "Fwd: %.2f, strafe: %.2f, turn: %.2f", forward, strafe, turn);

            boolean intakeActive = gamepad1.left_trigger > DEAD_BAND || gamepad1.right_trigger > DEAD_BAND;
            // Gamepad 2 B toggles the loader CRServo between stopped and active power.
            if (gamepad2.b && !prevLoaderB2) {
                loaderActive = !loaderActive;
                robot.loaderSystem.setPower(loaderActive
                        ? Loader.ACTIVE_POWER : Loader.REST_POWER);
            }
            prevLoaderB2 = gamepad2.b;
            if (gamepad1.a && !prevA) { ramp = !ramp; robot.setFlowerRampDeployed(ramp); } prevA = gamepad1.a;
            if (gamepad1.b && !prevB) resetToStart(); prevB = gamepad1.b;
            if (gamepad1.x && !prevX1) resetToStartXY(); prevX1 = gamepad1.x;
            if (gamepad1.y && !prevY1) {
                reversed = !reversed;
                robot.intakeSystem.setReversed(reversed);
                if (robot.shooter != null) robot.shooter.setReversed(reversed);
            }
            prevY1 = gamepad1.y;
            robot.intakeSystem.setRunning(intakeActive);
            if (gamepad2.dpad_up && !prevUp) targetRpm += RPM_STEP;
            if (gamepad2.dpad_down && !prevDown) targetRpm = Math.max(0, targetRpm - RPM_STEP);
            prevUp = gamepad2.dpad_up; prevDown = gamepad2.dpad_down;
            if (gamepad2.y && !prevY2) { auto = !auto; turretHold = robot.turretSystem.getCurrentPosition(); } prevY2 = gamepad2.y;
            if (gamepad2.x && !prevX2) { tracking = !tracking; turretHold = robot.turretSystem.getCurrentPosition(); } prevX2 = gamepad2.x;
            if (gamepad2.dpad_left) { robot.turretSystem.rotateLeft(); turretHold = robot.turretSystem.getCurrentPosition(); }
            else if (gamepad2.dpad_right) { robot.turretSystem.rotateRight(); turretHold = robot.turretSystem.getCurrentPosition(); }
            else if (tracking && robot.isOdometryReady()) { trackHive(); turretHold = robot.turretSystem.getCurrentPosition(); }
            else if (auto) holdTurret(); else robot.turretSystem.stopTurret();
            if (robot.shooter != null && (gamepad2.a || auto)) { robot.shooter.setTargetRPM(targetRpm); robot.shooter.update(); }
            else if (robot.shooter != null) robot.shooter.stop();
            robot.update();
            telemetry.addData("Flower ramp G1 A", ramp ? "DEPLOYED" : "RETRACTED");
            telemetry.addData("flowerRamp deployed / retracted", "%.3f / %.3f",
                    Robot.FLOWER_RAMP_DEPLOYED, Robot.FLOWER_RAMP_RETRACTED);
            telemetry.addData("flowerRamp status", robot.flowerRampServo1 != null
                    ? String.format("mapped, current %.3f", robot.flowerRampServo1.getPosition())
                    : "NOT FOUND in Robot Configuration");
            telemetry.addData("Odom (G1 X zeroes X/Y, B also heading)", robot.isOdometryReady()
                    ? String.format("X %.1f Y %.1f H %.1f", robot.getFieldX(), robot.getFieldY(),
                    Math.toDegrees(robot.getHeadingRadians()))
                    : "'pinpoint' not found in Robot Configuration");
            telemetry.addData("Shooter G2 A / D-pad", "%.0f RPM", targetRpm);
            telemetry.addData("Loader G2 B", robot.loaderSystem.isAvailable()
                    ? String.format("%s, power %.2f", loaderActive ? "ACTIVE" : "STOPPED",
                    robot.loaderSystem.getPower())
                    : "CRServo 'loader' not found in Robot Configuration");
            telemetry.addData("Intake G1 LT / RT", robot.intakeSystem.isAvailable()
                    ? (intakeActive ? "RUNNING" : "stopped")
                    : "motor 'intake' not found in Robot Configuration");
            telemetry.addData("G1 Y reverse", reversed ? "ON" : "OFF");
            telemetry.addData("Turret", robot.turretSystem.isAvailable()
                    ? String.format("power %.2f", robot.turretSystem.getPower())
                    : "motor 'turret' not found in Robot Configuration");
            if (robot.turretSystem.getFault() != null) telemetry.addData("TURRET STOPPED", robot.turretSystem.getFault());
            telemetry.addData("Hive tracking G2 X", !tracking ? "OFF" : robot.isOdometryReady() ? "ON (" + alliance() + ")" : "OFF: no odometry");
            telemetry.addData("Automatic G2 Y", auto ? "ON" : "OFF"); telemetry.update();
        }
        robot.drive(0, 0, 0); robot.intakeSystem.stopIntake(); robot.loaderSystem.setPower(Loader.REST_POWER); if (robot.shooter != null) robot.shooter.stop(); robot.turretSystem.stopTurret(); robot.close();
    }
    /** Points the turret at this alliance's hive using odometry. */
    private void trackHive() {
        double x = robot.getFieldX(), y = robot.getFieldY();
        double hiveX = "RED".equals(alliance()) ? HiveTurretAim.RED_HIVE_X : HiveTurretAim.BLUE_HIVE_X;
        double hiveY = HiveTurretAim.targetsAudienceCell(y) ? HiveTurretAim.AUDIENCE_CELL_Y : HiveTurretAim.SCORING_CELL_Y;
        double target = HiveTurretAim.turretTargetDeg(HiveTurretAim.robotRelativeDeg(
                HiveTurretAim.pivot(x, y), hiveX, hiveY, robot.getHeadingRadians()));
        double angle = HiveTurretAim.turretAngleDeg(robot.turretSystem.getCurrentPosition());
        robot.turretSystem.setPower(HiveTurretAim.power(target, angle));
    }
    private void resetToStart() {
        double[] start = HiveTurretAim.startPose("BLUE".equals(alliance()));
        robot.setPose(start[0], start[1], start[2]);
    }
    private void resetToStartXY() {
        double[] start = HiveTurretAim.startPose("BLUE".equals(alliance()));
        robot.setPose(start[0], start[1], robot.getHeadingRadians());
    }
    private void holdTurret() { int error = turretHold - robot.turretSystem.getCurrentPosition(); robot.turretSystem.setPower(Math.abs(error) < 8 ? 0 : Math.max(-HOLD_MAX, Math.min(HOLD_MAX, error * HOLD_KP))); }
    private static double dead(double value) { return Math.abs(value) < DEAD_BAND ? 0 : value; }
}
