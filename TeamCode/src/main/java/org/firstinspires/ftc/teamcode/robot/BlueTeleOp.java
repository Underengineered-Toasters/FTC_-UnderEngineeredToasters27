package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

/**
 * BLUE ALLIANCE TELEOP OPMODE (Mecanum Drive + Static Turret Hold)
 *
 * - Left Stick Y/X: Mecanum Drive & Strafe
 * - Right Stick X: Turn
 * - Turret holds static initial position with auto-return drift correction.
 */
@TeleOp(name = "Blue Alliance TeleOp", group = "Blue")
public class BlueTeleOp extends LinearOpMode {

    private final Robot robot = new Robot();

    // Intake direction state
    private boolean intakeInDirection = true;
    private boolean previousY = false;

    // Match loader servo state
    private boolean matchLoaderDown = false;
    private boolean previousA = false;

    @Override
    public void runOpMode() {

        robot.init(hardwareMap);

        // Record initial static turret position
        final int initialTurretPos = robot.turretSystem.getCurrentPosition();

        telemetry.addLine("=================================");
        telemetry.addLine("  BLUE ALLIANCE TELEOP READY     ");
        telemetry.addLine("  Mecanum Drive Enabled          ");
        telemetry.addLine("  Turret Mode: Static Position ");
        telemetry.addLine("=================================");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            robot.close();
            return;
        }

        while (opModeIsActive()) {

            List<AprilTagDetection> detections = robot.getAprilTagDetections();

            double drive  = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn   = -gamepad1.right_stick_x;

            // Apply Mecanum chassis drive
            robot.drive(drive, strafe, turn);

            // =========================================================================
            // STATIC TURRET POSITION HOLD & MANUAL D-PAD OVERRIDE
            // =========================================================================

            boolean dpadLeft  = gamepad1.dpad_left;
            boolean dpadRight = gamepad1.dpad_right;

            if (dpadLeft) {
                robot.turretSystem.rotateLeft();
            } else if (dpadRight) {
                robot.turretSystem.rotateRight();
            } else {
                int currentTurretPos = robot.turretSystem.getCurrentPosition();
                int errorTicks = currentTurretPos - initialTurretPos;
                int driftThresholdTicks = 150;

                if (Math.abs(errorTicks) > driftThresholdTicks) {
                    double returnPower = -Math.signum(errorTicks) * 0.30;
                    robot.turretSystem.setPower(returnPower);
                    telemetry.addData("Turret Hold", "Drift detected (error: %d ticks). Returning...", errorTicks);
                } else {
                    robot.turretSystem.stopTurret();
                    telemetry.addData("Turret Hold", "Static (Locked)");
                }
            }

            // =========================================================================
            // BUTTON Y: TOGGLE INTAKE DIRECTION
            // =========================================================================

            boolean currentY = gamepad1.y;

            if (currentY && !previousY) {
                intakeInDirection = !intakeInDirection;
            }

            previousY = currentY;

            // =========================================================================
            // BUTTON A: MATCH LOADER SERVO DOWN 110° (WITH TOUCH SENSOR HALT)
            // =========================================================================

            boolean currentA = gamepad1.a;

            if (currentA && !previousA) {
                matchLoaderDown = !matchLoaderDown;
                robot.setMatchLoaderDown(matchLoaderDown);
            }

            previousA = currentA;

            robot.update();
            robot.updateOdometry();
            if (robot.isMatchLoaderTouchPressed()) {
                matchLoaderDown = false;
            }

            // =========================================================================
            // TRIGGERS & INTAKE / SHOOTER CONTROLS
            // =========================================================================

            double intakeTrigger  = gamepad1.left_trigger;
            double shooterTrigger = gamepad1.right_trigger;
            boolean buttonX       = gamepad1.x;

            // SHOOTER CONTROL (Right Trigger)
            if (shooterTrigger > 0.05) {
                robot.shooter1System.spinForwardMaxSpeed();
                robot.shooter2System.spinForwardMaxSpeed();
            } else {
                robot.shooter1System.spinDown();
                robot.shooter2System.spinDown();
            }

            // INTAKE CONTROL (Left Trigger / Button X)
            if (buttonX) {
                robot.intakeSystem.intakeOut();
            } else if (intakeTrigger > 0.05) {
                if (intakeInDirection) {
                    robot.intakeSystem.intakeIn();
                } else {
                    robot.intakeSystem.intakeOut();
                }
            } else {
                robot.intakeSystem.stopIntake();
            }

            // =========================================================================
            // TELEMETRY
            // =========================================================================

            telemetry.addLine("------------------------------");
            telemetry.addData("Drive Left Power", "%.2f", robot.getLeftPower());
            telemetry.addData("Drive Right Power", "%.2f", robot.getRightPower());

            telemetry.addLine("------------------------------");
            telemetry.addData("Turret Ticks", "%d (Initial: %d)", robot.turretSystem.getCurrentPosition(), initialTurretPos);
            telemetry.addData("Turret Limit Switch", robot.turretSystem.isLimitReached() ? "ACTIVATED (mag)" : "OPEN");

            telemetry.addLine("------------------------------");
            telemetry.addData("Intake Direction (Y)", intakeInDirection ? "IN" : "OUT");
            telemetry.addData("Shooter Power", "S1: %.2f | S2: %.2f", robot.shooter1System.getCurrentPower(), robot.shooter2System.getCurrentPower());

            telemetry.addLine("------------------------------");
            telemetry.addData("Match Loader Servo (A)", matchLoaderDown ? "DOWN (110°)" : "UP (Rest)");
            telemetry.addData("Touch Sensor", robot.isMatchLoaderTouchPressed() ? "TOUCHED (HALTED)" : "OPEN");

            telemetry.update();
        }

        robot.intakeSystem.stopIntake();
        robot.shooter1System.spinDown();
        robot.shooter2System.spinDown();
        robot.turretSystem.stopTurret();
        robot.close();
    }
}
