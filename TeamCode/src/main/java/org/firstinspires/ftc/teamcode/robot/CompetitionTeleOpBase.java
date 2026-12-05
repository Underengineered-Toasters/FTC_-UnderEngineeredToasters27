package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

/** Shared controller mapping; this base is not an OpMode, so only Red/Blue appear on Driver Station. */
public abstract class CompetitionTeleOpBase extends LinearOpMode {
    private static final double DEADBAND = 0.05;
    private static final double SHOOTER_STEP = 0.05;
    private static final double SHOOTER_MAX = 0.50;
    private static final double HOLD_KP = 0.001;
    private static final double HOLD_MAX = 0.20;

    private final Robot robot = new Robot();
    private boolean rampDeployed, autoMode, lastG1A, lastG1B, lastG2Y, lastUp, lastDown;
    private double shooterPower = 0.35;
    private int turretHoldTicks;

    protected abstract String allianceName();

    @Override public final void runOpMode() {
        robot.init(hardwareMap);
        turretHoldTicks = robot.turretSystem.getCurrentPosition();
        telemetry.addLine(allianceName() + " competition TeleOp ready");
        telemetry.addLine("G1: sticks drive, LT out, RT in, A ramp, B reset odom");
        telemetry.addLine("G2: A shoot, D-pad speed/turret, Y automatic shooter/turret");
        telemetry.update();
        waitForStart();
        while (opModeIsActive()) {
            drive(); intake(); ramp(); resetOdom(); shooterAndTurret();
            robot.update(); telemetry(); telemetry.update();
        }
        robot.drive(0, 0, 0); robot.intakeSystem.stopIntake();
        robot.shooter1System.spinDown(); robot.shooter2System.spinDown(); robot.turretSystem.stopTurret(); robot.close();
    }

    private void drive() {
        robot.drive(deadband(-gamepad1.left_stick_y), deadband(gamepad1.left_stick_x),
                deadband(-gamepad1.right_stick_x));
    }
    private void intake() {
        if (gamepad1.left_trigger > DEADBAND && gamepad1.right_trigger <= DEADBAND) robot.intakeSystem.intakeOut();
        else if (gamepad1.right_trigger > DEADBAND && gamepad1.left_trigger <= DEADBAND) robot.intakeSystem.intakeIn();
        else robot.intakeSystem.stopIntake();
    }
    private void ramp() {
        if (gamepad1.a && !lastG1A) { rampDeployed = !rampDeployed; robot.setFlowerRampDeployed(rampDeployed); }
        lastG1A = gamepad1.a;
    }
    private void resetOdom() {
        if (gamepad1.b && !lastG1B) robot.setPose(0, 0, 0);
        lastG1B = gamepad1.b;
    }
    private void shooterAndTurret() {
        if (gamepad2.dpad_up && !lastUp) shooterPower = Math.min(SHOOTER_MAX, shooterPower + SHOOTER_STEP);
        if (gamepad2.dpad_down && !lastDown) shooterPower = Math.max(0, shooterPower - SHOOTER_STEP);
        lastUp = gamepad2.dpad_up; lastDown = gamepad2.dpad_down;
        if (gamepad2.y && !lastG2Y) { autoMode = !autoMode; turretHoldTicks = robot.turretSystem.getCurrentPosition(); }
        lastG2Y = gamepad2.y;

        if (gamepad2.dpad_left) { robot.turretSystem.rotateLeft(); turretHoldTicks = robot.turretSystem.getCurrentPosition(); }
        else if (gamepad2.dpad_right) { robot.turretSystem.rotateRight(); turretHoldTicks = robot.turretSystem.getCurrentPosition(); }
        else if (autoMode) holdTurret(); else robot.turretSystem.stopTurret();

        if (gamepad2.a || autoMode) { robot.shooter1System.setForwardPower(shooterPower); robot.shooter2System.setForwardPower(shooterPower); }
        else { robot.shooter1System.spinDown(); robot.shooter2System.spinDown(); }
    }
    private void holdTurret() {
        int error = turretHoldTicks - robot.turretSystem.getCurrentPosition();
        if (Math.abs(error) < 8) { robot.turretSystem.stopTurret(); return; }
        robot.turretSystem.setPower(Math.max(-HOLD_MAX, Math.min(HOLD_MAX, error * HOLD_KP)));
    }
    private void telemetry() {
        telemetry.addData("Alliance", allianceName());
        telemetry.addData("Flower Ramp (G1 A)", rampDeployed ? "DEPLOYED" : "RETRACTED");
        telemetry.addData("Pose after reset (G1 B)", "X %.1f, Y %.1f", robot.getFieldX(), robot.getFieldY());
        telemetry.addData("Shooter Power (G2 D-pad)", "%.0f%%", shooterPower * 100);
        telemetry.addData("Auto Shooter/Turret (G2 Y)", autoMode ? "ON" : "OFF");
        telemetry.addData("Turret", "%d ticks, %.2f", robot.turretSystem.getCurrentPosition(), robot.turretSystem.getPower());
    }
    private static double deadband(double value) { return Math.abs(value) < DEADBAND ? 0 : value; }
}
