package org.firstinspires.ftc.teamcode.robot.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.robot.subsystems.DualShooterSubsystem;

/**
 * Open-loop power-to-RPM test OpMode for the belted dual shooter.
 * Commands the same power magnitude to each configured shooter without PIDF.
 * Encoder hardware reports wheel RPM. Servo-port controllers require an external tachometer.
 * Adjust MOTOR_POWER live in FTC Dashboard or via Gamepad 1 D-Pad.
 *
 * Controls:
 *  - Gamepad 1 A: Toggle shooter ON / OFF
 *  - Gamepad 1 B: Stop shooter and zero MOTOR_POWER
 *  - Gamepad 1 D-Pad Up / Down: Adjust power by +/- 0.05
 *  - Gamepad 1 D-Pad Right / Left: Adjust power by +/- 0.01
 *  - Gamepad 1 X: Record current power and encoder RPM when available
 */
@Config
@TeleOp(name = "Open-Loop Power to RPM", group = "Calibration")
public class OpenLoopPowerToRpm extends LinearOpMode {

    public static volatile double MOTOR_POWER = 0.51;
    private double MOTOR_POWER_OFFSET = 0.0;

    private boolean enabled = false;
    private String lastSample = "None (press X to record a sample)";

    private boolean prevA = false, prevB = false, prevX = false;
    private boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        CRServo primaryServo = hardwareMap.tryGet(CRServo.class, "shooter1");
        if (primaryServo == null) {
            primaryServo = hardwareMap.tryGet(CRServo.class, "shooter");
        }
        CRServo secondaryServo = hardwareMap.tryGet(CRServo.class, "shooter2");
        DualShooterSubsystem shooter = DualShooterSubsystem.tryCreate(hardwareMap, true);
        if (shooter == null && primaryServo == null && secondaryServo == null) {
            telemetry.addLine("No shooter found. Check the active Control Hub configuration.");
            telemetry.addLine("Use CRServo or encoder DC motor entries named shooter1 and shooter2.");
            telemetry.update();
            waitForStart();
            return;
        }

        try {
            applyPower(shooter, primaryServo, secondaryServo, 0.0);
            if (shooter == null) {
                telemetry.addData("Servo-port shooters", "1: %s | 2: %s",
                        primaryServo != null ? "mapped" : "missing",
                        secondaryServo != null ? "mapped" : "missing");
                telemetry.addLine("Use a tachometer for actual wheel RPM.");
                telemetry.update();
            }
            waitForStart();

            while (opModeIsActive()) {
                updateControls();
                double requestedPower = MOTOR_POWER + MOTOR_POWER_OFFSET;
                double appliedPower = enabled ? clipPower(requestedPower) : 0.0;
                applyPower(shooter, primaryServo, secondaryServo, appliedPower);
                boolean recordSample = gamepad1.x && !prevX;
                prevX = gamepad1.x;

                telemetry.addData("Status", enabled ? "RUNNING" : "STOPPED (Press A)");
                telemetry.addData("Dashboard / D-pad Power", "%.3f", requestedPower);
                telemetry.addData("Applied Power", "%.3f", appliedPower);
                if (shooter != null) {
                    double masterRpm = shooter.getMasterWheelRPM();
                    double followerRpm = shooter.getFollowerWheelRPM();
                    double avgRpm = (masterRpm + followerRpm) / 2.0;
                    telemetry.addData("Wheel RPM (avg)", "%.1f", avgRpm);
                    telemetry.addData("Master / Follower RPM", "%.1f / %.1f", masterRpm, followerRpm);
                    double masterPower = shooter.getMasterPower();
                    double followerPower = shooter.getFollowerPower();
                    telemetry.addData("Master / Follower Power", "%.3f / %.3f",
                            masterPower, followerPower);
                    telemetry.addData("Gear Ratio (wheel/motor)", "%.3f",
                            DualShooterSubsystem.GEAR_RATIO_WHEEL_OVER_MOTOR);
                    if (recordSample) {
                        lastSample = String.format(
                                "Command %.3f | M/F power %.3f / %.3f | Avg %.1f RPM (M %.1f / F %.1f)",
                                appliedPower, masterPower, followerPower, avgRpm, masterRpm, followerRpm);
                    }
                } else {
                    String primaryPower = primaryServo == null
                            ? "Not mapped" : String.format("%.3f", primaryServo.getPower());
                    String secondaryPower = secondaryServo == null
                            ? "Not mapped" : String.format("%.3f", secondaryServo.getPower());
                    telemetry.addData("Servo 1 Power", primaryPower);
                    telemetry.addData("Servo 2 Power", secondaryPower);
                    telemetry.addLine("RPM unavailable through servo ports. Use a tachometer.");
                    if (recordSample) {
                        lastSample = String.format(
                                "Command %.3f | Servo 1 %s | Servo 2 %s | RPM: use tachometer",
                                appliedPower, primaryPower, secondaryPower);
                    }
                }
                telemetry.addData("Last Recorded Sample", lastSample);
                telemetry.update();
            }
        } finally {
            applyPower(shooter, primaryServo, secondaryServo, 0.0);
        }
    }

    private void applyPower(DualShooterSubsystem shooter, CRServo primaryServo,
                            CRServo secondaryServo, double power) {
        if (shooter != null) {
            shooter.setOpenLoopPower(power);
        } else {
            // Match the reverse directions used by the individual shooter subsystems.
            if (primaryServo != null) primaryServo.setPower(-power);
            if (secondaryServo != null) secondaryServo.setPower(power);
        }
    }

    private void updateControls() {
        if (gamepad1.a && !prevA) enabled = !enabled;
        prevA = gamepad1.a;

        if (gamepad1.b && !prevB) {
            enabled = false;
        }
        prevB = gamepad1.b;

        if (gamepad1.dpad_up && !prevUp) MOTOR_POWER_OFFSET = round3(MOTOR_POWER_OFFSET + 0.05);
        prevUp = gamepad1.dpad_up;

        if (gamepad1.dpad_down && !prevDown) MOTOR_POWER_OFFSET = round3(MOTOR_POWER_OFFSET - 0.05);
        prevDown = gamepad1.dpad_down;

        if (gamepad1.dpad_right && !prevRight) MOTOR_POWER_OFFSET = round3(MOTOR_POWER_OFFSET + 0.01);
        prevRight = gamepad1.dpad_right;

        if (gamepad1.dpad_left && !prevLeft) MOTOR_POWER_OFFSET = round3(MOTOR_POWER_OFFSET - 0.01);
        prevLeft = gamepad1.dpad_left;
    }

    private double round3(double v) {
        return clipPower(Math.round(v * 1000.0) / 1000.0);
    }

    private double clipPower(double power) {
        return Double.isFinite(power) ? Math.max(0.0, Math.min(1.0, power)) : 0.0;
    }
}
