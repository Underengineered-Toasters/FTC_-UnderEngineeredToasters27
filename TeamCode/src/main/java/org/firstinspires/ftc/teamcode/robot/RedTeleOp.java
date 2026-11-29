package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

/**
 * RED ALLIANCE TELEOP OPMODE (Mecanum Drive + Static Turret Hold + Right Trigger Intake/Shooter)
 *
 * - Left Stick Y: Forward/Backward
 * - Left Stick X: Strafe Left/Right
 * - Right Stick X: Turn Left/Right
 * - Right Trigger: Activates both Shooters (at 50% half speed) AND Intake simultaneously.
 * - Turret holds static initial position with auto-return drift correction.
 */
@TeleOp(name = "Red Alliance TeleOp", group = "Red")
public class RedTeleOp extends LinearOpMode {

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
        telemetry.addLine("   RED ALLIANCE TELEOP READY     ");
        telemetry.addLine("  Mecanum Drive Active           ");
        telemetry.addLine("  Right Trigger = Shooter + Intake ");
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

            // Apply 4-wheel Mecanum chassis drive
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
                } else {
                    robot.turretSystem.stopTurret();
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
            if (robot.isMatchLoaderTouchPressed()) {
                matchLoaderDown = false;
            }

            // =========================================================================
            // TRIGGERS & INTAKE / SHOOTER CONTROLS
            // =========================================================================

            double intakeTrigger  = gamepad1.left_trigger;
            double shooterTrigger = gamepad1.right_trigger;
            boolean buttonX       = gamepad1.x;

            // RIGHT TRIGGER: Binds both Shooter (at 50% half speed) AND Intake together!
            if (shooterTrigger > 0.05) {
                robot.shooter1System.spinForwardMaxSpeed(); // 50% power
                robot.shooter2System.spinForwardMaxSpeed(); // 50% power
                robot.intakeSystem.intakeIn();              // Intake active
            } else {
                robot.shooter1System.spinDown();
                robot.shooter2System.spinDown();

                // INTAKE CONTROL (Left Trigger / Button X / or separate manual)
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
            telemetry.addData("Intake Power", "%.2f", robot.intakeSystem.getPower());
            telemetry.addData("Shooter Power (50%)", "S1: %.2f | S2: %.2f", robot.shooter1System.getCurrentPower(), robot.shooter2System.getCurrentPower());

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
