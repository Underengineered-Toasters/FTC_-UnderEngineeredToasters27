package org.firstinspires.ftc.teamcode.robot.teleops;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.subsystems.Robot;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

/**
 * BLUE ALLIANCE TELEOP OPMODE (Static Turret Hold + Right Trigger Intake/Shooter)
 *
 * - Right Trigger: Activates both Shooters (at 50% half speed) AND Intake simultaneously.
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
        String pinpointName = Constants.localizerConfig.name.get();
        GoBildaPinpointDriver pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, pinpointName);
        PinpointLocalizer odometry = pinpoint == null ? null
                : new PinpointLocalizer(hardwareMap, Constants.localizerConfig);

        // Record initial static turret position
        final int initialTurretPos = robot.turretSystem.getCurrentPosition();

        telemetry.addLine("=================================");
        telemetry.addLine("  BLUE ALLIANCE TELEOP READY     ");
        telemetry.addLine("  Right Trigger = Shooter + Intake ");
        telemetry.addLine("=================================");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            robot.close();
            return;
        }

        if (odometry != null) {
            odometry.setPose(Pose.zero());
        }

        while (opModeIsActive()) {

            List<AprilTagDetection> detections = robot.getAprilTagDetections();

            double drive = -gamepad1.left_stick_y;
            double turn  = -gamepad1.right_stick_x;

            // Apply chassis drive
            robot.drive(drive, turn);

            // ===  b=================================================================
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

            if (odometry == null) {
                telemetry.addData("Pinpoint", "Device '%s' is not configured", pinpointName);
            } else {
                odometry.update();
                GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
                telemetry.addData("Pinpoint", status);
                if (status == GoBildaPinpointDriver.DeviceStatus.READY) {
                    Pose pose = odometry.state().pose();
                    telemetry.addData("Odometry X (in)", "%.2f", pose.x());
                    telemetry.addData("Odometry Y (in)", "%.2f", pose.y());
                    telemetry.addData("Odometry heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
                }
            }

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
