package org.firstinspires.ftc.teamcode.robot.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.subsystems.EncoderDualShooterSubsystem;

@Config
@TeleOp(name = "Shot RPM Table Calibrator", group = "Calibration")
public class ShotRpmTableCalibrator extends LinearOpMode {

    public static double TARGET_RPM = 2800.0;
    public static double SHOT_DISTANCE_INCHES = 48.0;
    public static String LOCATION_LABEL = "Spot_1";

    // Tunable PIDF gains (adjust live in FTC Dashboard)
    public static double KP = 0.0;
    public static double KI = 0.0;
    public static double KD = 0.0;
    public static double KF_SCALE = 1.0;

    private EncoderDualShooterSubsystem shooter;
    private boolean enabled = false;
    private String lastSample = "None (press X to record distance/spot -> target RPM)";

    private boolean prevA = false, prevB = false, prevX = false;
    private boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        shooter = EncoderDualShooterSubsystem.tryCreate(hardwareMap, false);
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
            TARGET_RPM = Math.max(0.0, TARGET_RPM);

            double commandedRpm = enabled ? TARGET_RPM : 0.0;
            shooter.setTuningGains(KP, KI, KD, KF_SCALE);
            shooter.setTargetRPM(commandedRpm);
            shooter.update();

            double avgRpm = shooter.getCurrentWheelRPM();
            double masterRpm = shooter.getMasterWheelRPM();
            double followerRpm = shooter.getFollowerWheelRPM();

            if (gamepad1.x && !prevX) {
                lastSample = String.format(
                        "{ %.1f, %.1f }, // %s: actualAvg=%.1f RPM (M %.1f / F %.1f) [KP=%.6f KI=%.6f KD=%.6f KF_SCALE=%.2f]",
                        SHOT_DISTANCE_INCHES, TARGET_RPM, LOCATION_LABEL,
                        avgRpm, masterRpm, followerRpm, KP, KI, KD, KF_SCALE
                );
            }
            prevX = gamepad1.x;

            telemetry.addData("Status", enabled ? "RUNNING (Closed-Loop)" : "STOPPED (Press A)");
            telemetry.addData("Location Label", LOCATION_LABEL);
            telemetry.addData("Shot Distance (in)", "%.1f", SHOT_DISTANCE_INCHES);
            telemetry.addData("Target RPM", "%.1f", shooter.getTargetWheelRPM());
            telemetry.addData("Actual Wheel RPM (avg)", "%.1f", avgRpm);
            telemetry.addData("Master / Follower RPM", "%.1f / %.1f", masterRpm, followerRpm);
            telemetry.addData("Gains", "KP=%.6f KI=%.6f KD=%.6f KF_SCALE=%.2f",
                    KP, KI, KD, KF_SCALE);
            telemetry.addData("Last Recorded Table Row", lastSample);
            telemetry.update();
        }

        shooter.stop();
    }

    private void updateControls() {
        if (gamepad1.a && !prevA) enabled = !enabled;
        prevA = gamepad1.a;

        if (gamepad1.b && !prevB) {
            enabled = false;
            TARGET_RPM = 0.0;
        }
        prevB = gamepad1.b;

        if (gamepad1.dpad_up && !prevUp) TARGET_RPM += 50.0;
        prevUp = gamepad1.dpad_up;

        if (gamepad1.dpad_down && !prevDown) TARGET_RPM -= 50.0;
        prevDown = gamepad1.dpad_down;

        if (gamepad1.dpad_right && !prevRight) TARGET_RPM += 25.0;
        prevRight = gamepad1.dpad_right;

        if (gamepad1.dpad_left && !prevLeft) TARGET_RPM -= 25.0;
        prevLeft = gamepad1.dpad_left;
    }
}