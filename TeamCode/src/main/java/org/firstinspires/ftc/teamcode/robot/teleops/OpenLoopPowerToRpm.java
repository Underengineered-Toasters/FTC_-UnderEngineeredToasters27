package org.firstinspires.ftc.teamcode.robot.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.subsystems.DualShooterSubsystem;

/**
 * Open-loop power-to-RPM test OpMode for the belted dual shooter.
 * Drives both motors through {@link DualShooterSubsystem} at the same raw power (no PIDF)
 * so you can measure steady-state wheel RPM per power level, e.g. to fit kF.
 * Adjust MOTOR_POWER live in FTC Dashboard or via Gamepad 1 D-Pad.
 *
 * Controls:
 *  - Gamepad 1 A: Toggle shooter ON / OFF
 *  - Gamepad 1 B: Stop shooter and zero MOTOR_POWER
 *  - Gamepad 1 D-Pad Up / Down: Adjust power by +/- 0.05
 *  - Gamepad 1 D-Pad Right / Left: Adjust power by +/- 0.01
 *  - Gamepad 1 X: Log current (power, RPM) data point to telemetry
 */
@Config
@TeleOp(name = "Open-Loop Power to RPM", group = "Calibration")
public class OpenLoopPowerToRpm extends LinearOpMode {

    public static double MOTOR_POWER = 0.0;

    private DualShooterSubsystem shooter;
    private boolean enabled = false;
    private String lastSample = "None (press X to record power -> RPM)";

    private boolean prevA = false, prevB = false, prevX = false;
    private boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        shooter = DualShooterSubsystem.tryCreate(hardwareMap, false);
        if (shooter == null) {
            telemetry.addLine("ERROR: dual shooter motors not found.");
            telemetry.addLine("Expected DcMotors 'shooter1' (or 'shooter') and 'shooter2'.");
            telemetry.update();
            waitForStart();
            return;
        }
        waitForStart();

        while (opModeIsActive()) {
            updateControls();
            MOTOR_POWER = Math.max(0.0, Math.min(1.0, MOTOR_POWER));

            double appliedPower = enabled ? MOTOR_POWER : 0.0;
            shooter.setOpenLoopPower(appliedPower);

            double masterRpm = shooter.getMasterWheelRPM();
            double followerRpm = shooter.getFollowerWheelRPM();
            double avgRpm = shooter.getCurrentWheelRPM();

            if (gamepad1.x && !prevX) {
                lastSample = String.format("power=%.3f -> %.1f RPM (M %.1f / F %.1f)",
                        appliedPower, avgRpm, masterRpm, followerRpm);
            }
            prevX = gamepad1.x;

            telemetry.addData("Status", enabled ? "RUNNING" : "STOPPED (Press A)");
            telemetry.addData("Applied Power", "%.3f", appliedPower);
            telemetry.addData("Wheel RPM (avg)", "%.1f", avgRpm);
            telemetry.addData("Master / Follower RPM", "%.1f / %.1f", masterRpm, followerRpm);
            telemetry.addData("Master / Follower Power", "%.3f / %.3f",
                    shooter.getMasterPower(), shooter.getFollowerPower());
            telemetry.addData("Gear Ratio (wheel/motor)", "%.3f",
                    DualShooterSubsystem.GEAR_RATIO_WHEEL_OVER_MOTOR);
            telemetry.addData("Last Recorded Sample", lastSample);
            telemetry.update();
        }

        shooter.stop();
    }

    private void updateControls() {
        if (gamepad1.a && !prevA) enabled = !enabled;
        prevA = gamepad1.a;

        if (gamepad1.b && !prevB) {
            enabled = false;
            MOTOR_POWER = 0.0;
        }
        prevB = gamepad1.b;

        if (gamepad1.dpad_up && !prevUp) MOTOR_POWER = round3(MOTOR_POWER + 0.05);
        prevUp = gamepad1.dpad_up;

        if (gamepad1.dpad_down && !prevDown) MOTOR_POWER = round3(MOTOR_POWER - 0.05);
        prevDown = gamepad1.dpad_down;

        if (gamepad1.dpad_right && !prevRight) MOTOR_POWER = round3(MOTOR_POWER + 0.01);
        prevRight = gamepad1.dpad_right;

        if (gamepad1.dpad_left && !prevLeft) MOTOR_POWER = round3(MOTOR_POWER - 0.01);
        prevLeft = gamepad1.dpad_left;
    }

    private double round3(double v) {
        return Math.round(v * 1000.0) / 1000.0;
    }
}
