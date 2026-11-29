package org.firstinspires.ftc.teamcode.robot.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.subsystems.DualShooterSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;

/**
 * Open-loop power-to-RPM test OpMode for the belted dual shooter.
 * Commands the same power magnitude to each configured shooter without PIDF.
 * Optional hub encoder inputs measure motor RPM independently of the servo power commands.
 * Adjust MOTOR_POWER live in FTC Dashboard or via Gamepad 1 D-Pad.
 *
 * Controls:
 *  - Gamepad 1 A: Toggle shooter, intake, and transfer ON / OFF
 *  - Gamepad 1 B: Stop shooter, intake, and transfer
 *  - Gamepad 1 D-Pad Up / Down: Adjust power by +/- 0.05
 *  - Gamepad 1 D-Pad Right / Left: Adjust power by +/- 0.01
 *  - Gamepad 1 X: Record current shooter power and measured RPM when available
 */
@Config
@TeleOp(name = "Open-Loop Power to RPM", group = "Calibration")
public class OpenLoopPowerToRpm extends LinearOpMode {

    public static volatile double MOTOR_POWER = 0.0;
    private double MOTOR_POWER_OFFSET = 0.0;

    private boolean enabled = false;
    private String lastSample = "None (press X to record a sample)";

    private boolean prevA = false, prevB = false, prevX = false;
    private boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false;


    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        DualShooterSubsystem shooter = DualShooterSubsystem.tryCreateServoShooter(hardwareMap);
        if (shooter == null) {
            telemetry.addLine("No shooter found. Check the active Control Hub configuration.");
            telemetry.addLine("Use Continuous Rotation Servo entries named shooter1 and shooter2.");
            telemetry.update();
            waitForStart();
            return;
        }

        Intake intake = new Intake();
        intake.init(hardwareMap);
        try {
            shooter.stop();

            waitForStart();

            while (opModeIsActive()) {
                updateControls();
                double requestedPower = MOTOR_POWER + MOTOR_POWER_OFFSET;
                double appliedPower = enabled ? clipPower(requestedPower) : 0.0;
                shooter.setOpenLoopPower(appliedPower);
                boolean feeding = appliedPower > 0.0;
                intake.setPower(feeding ? Intake.INTAKE_IN : Intake.INTAKE_STOP);
                intake.setTransferRunning(feeding);
                boolean recordSample = gamepad1.x && !prevX;
                prevX = gamepad1.x;

                telemetry.addData("Shooter Control", "Servo ports");
                telemetry.addData("Status", enabled ? "RUNNING" : "STOPPED (Press A)");
                telemetry.addData("Dashboard / D-pad Power", "%.3f", requestedPower);
                telemetry.addData("Applied Power", "%.3f", appliedPower);
                double masterPower = shooter.getMasterPower();
                String primaryPower = Double.isNaN(masterPower)
                        ? "Not mapped" : String.format("%.3f", masterPower);
                telemetry.addData("Servo 1 Power", primaryPower);
                String primaryRPM = formatMotorRPM(shooter.getPrimaryRPM());
                telemetry.addData("Primary RPM", primaryRPM);
                if (recordSample) {
                    lastSample = String.format(
                            "Command %.3f | Servo 1 %s (%s)",
                            appliedPower, primaryPower, primaryRPM);
                }
                telemetry.addData("Last Recorded Sample", lastSample);
                telemetry.update();
            }
        } finally {
            intake.setTransferRunning(false);
            intake.stopIntake();
            shooter.stop();
        }
    }

    private String formatMotorRPM(double rpm) {
        return Double.isFinite(rpm) ? String.format("%.1f RPM", rpm) : "Encoder RPM unavailable";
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
