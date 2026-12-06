package org.firstinspires.ftc.teamcode.robot.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Robot;

/** Shared two-controller competition mapping; only Red/Blue subclasses are selectable. */
public abstract class CompetitionTeleOpBase extends LinearOpMode {
    private static final double DEAD_BAND = .05, RPM_STEP = 100, HOLD_KP = .001, HOLD_MAX = .20;
    private final Robot robot = new Robot();
    private boolean ramp, auto, prevA, prevB, prevY, prevUp, prevDown;
    private double targetRpm = 2800;
    private int turretHold;
    protected abstract String alliance();

    @Override public final void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot.init(hardwareMap); turretHold = robot.turretSystem.getCurrentPosition();
        telemetry.addLine(alliance() + " competition controls ready");
        telemetry.addLine("Drive build: FL FWD, FR REV, BL REV, BR FWD + stick remap v2"); // proves which code is deployed
        telemetry.update(); waitForStart();
        while (opModeIsActive()) {
            // Remapped from on-robot testing: with this wiring/config, Robot.drive's "forward" input turns
            // right, its "turn" input drives forward, and its "strafe" input is mirrored.
            double turn_wrong = dead(gamepad1.right_stick_x);
            double strafe = dead(-gamepad1.left_stick_x);
            double forward_wrong = dead(-gamepad1.left_stick_y);
            // For some reason we are not comprehending, we have to switch forward and turn.
            double forward = turn_wrong;
            double turn = forward_wrong;
            robot.drive(forward, strafe, turn);
            telemetry.addData("Drive", "Fwd: %.2f, strafe: %.2f, turn: %.2f", forward, strafe, turn);

            boolean intakeOut = gamepad1.left_trigger > DEAD_BAND;
            boolean intakeIn = gamepad1.right_trigger > DEAD_BAND;
            if (intakeOut && !intakeIn) robot.intakeSystem.intakeOut();
            else if (intakeIn && !intakeOut) robot.intakeSystem.intakeIn();
            else robot.intakeSystem.stopIntake();
            // Feed the transfer whenever the intake is drawing game pieces inward.
            robot.intakeSystem.setTransferRunning(intakeIn && !intakeOut);
            // Gamepad 2 right trigger moves the positional loader servo from rest to active.
            robot.intakeSystem.setLoaderPosition(Intake.LOADER_REST_POSITION
                    + (Intake.LOADER_ACTIVE_POSITION - Intake.LOADER_REST_POSITION)
                    * gamepad2.right_trigger);
            if (gamepad1.a && !prevA) { ramp = !ramp; robot.setFlowerRampDeployed(ramp); } prevA = gamepad1.a;
            if (gamepad1.b && !prevB) robot.setPose(0, 0, 0); prevB = gamepad1.b;
            if (gamepad2.dpad_up && !prevUp) targetRpm += RPM_STEP;
            if (gamepad2.dpad_down && !prevDown) targetRpm = Math.max(0, targetRpm - RPM_STEP);
            prevUp = gamepad2.dpad_up; prevDown = gamepad2.dpad_down;
            if (gamepad2.y && !prevY) { auto = !auto; turretHold = robot.turretSystem.getCurrentPosition(); } prevY = gamepad2.y;
            if (gamepad2.dpad_left) { robot.turretSystem.rotateLeft(); turretHold = robot.turretSystem.getCurrentPosition(); }
            else if (gamepad2.dpad_right) { robot.turretSystem.rotateRight(); turretHold = robot.turretSystem.getCurrentPosition(); }
            else if (auto) holdTurret(); else robot.turretSystem.stopTurret();
            if (robot.shooter != null && (gamepad2.a || auto)) { robot.shooter.setTargetRPM(targetRpm); robot.shooter.update(); }
            else if (robot.shooter != null) robot.shooter.stop();
            robot.update();
            telemetry.addData("Flower ramp G1 A", ramp ? "DEPLOYED" : "RETRACTED");
            if (robot.flowerRampServo1 != null) {
                telemetry.addData("Flower ramp Servo1:", "%.2f", robot.flowerRampServo1.getPosition());
                telemetry.addData("Flower ramp Servo2:", "%.2f", robot.flowerRampServo2.getPosition());
            }
            telemetry.addData("Odom reset G1 B", "X %.1f Y %.1f", robot.getFieldX(), robot.getFieldY());
            telemetry.addData("Shooter G2 A / D-pad", "%.0f RPM", targetRpm);
            telemetry.addData("Loader G2 RT", "position %.2f", robot.intakeSystem.getLoaderPosition());
            telemetry.addData("Transfer", robot.intakeSystem.hasTransferMotor()
                    ? (intakeIn && !intakeOut ? "RUNNING with intake-in" : "stopped")
                    : "motor 'transfer' not found in Robot Configuration");
            telemetry.addData("Turret", robot.turretSystem.isAvailable()
                    ? String.format("power %.2f", robot.turretSystem.getPower())
                    : "motor 'turret' not found in Robot Configuration");
            telemetry.addData("Automatic G2 Y", auto ? "ON" : "OFF"); telemetry.update();
        }
        robot.drive(0, 0, 0); robot.intakeSystem.stopIntake(); robot.intakeSystem.setTransferRunning(false); robot.intakeSystem.setLoaderPosition(Intake.LOADER_REST_POSITION); if (robot.shooter != null) robot.shooter.stop(); robot.turretSystem.stopTurret(); robot.close();
    }
    private void holdTurret() { int error = turretHold - robot.turretSystem.getCurrentPosition(); robot.turretSystem.setPower(Math.abs(error) < 8 ? 0 : Math.max(-HOLD_MAX, Math.min(HOLD_MAX, error * HOLD_KP))); }
    private static double dead(double value) { return Math.abs(value) < DEAD_BAND ? 0 : value; }
}
