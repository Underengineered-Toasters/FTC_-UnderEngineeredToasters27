package org.firstinspires.ftc.teamcode.robot.teleops;//
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

// import org.firstinspires.ftc.teamcode.robot.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.EncoderDualShooterSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
// import org.firstinspires.ftc.teamcode.robot.subsystems.Loader;
import org.firstinspires.ftc.teamcode.robot.subsystems.RpmPowerLookupTable;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * Calibration OpMode to compare target and measured RPM using PID gains and a feedforward table.
 * The PID gains, integral limit, and both target RPM presets can be edited live in FTC Dashboard.
 *
 * Controls (Gamepad 1):
 *  - A: Run shooter and intake at the lower RPM preset
 *  - B: Run shooter and intake at the higher RPM preset
 *  - Left bumper: Stop shooter and intake
 *  - X: Record current (target RPM, measured RPM) entry into the table (only while running)
 *  - Y: Print full sorted Target RPM -> Measured RPM table to Logcat / Telemetry
 */
@Config
@TeleOp(name = "Shot RPM Table Calibrator", group = "Calibration")
public class ShotRpmTableCalibrator extends LinearOpMode {

    public static final class ShotEntry {
        public final double targetRpm;
        public final double rpm;

        public ShotEntry(double targetRpm, double rpm) {
            this.targetRpm = targetRpm;
            this.rpm = rpm;
        }
    }

    private static final RpmPowerLookupTable FF_TABLE = new RpmPowerLookupTable(List.of(
            new RpmPowerLookupTable.Entry(0, 0.0),
            new RpmPowerLookupTable.Entry(2800, 0.594),
            new RpmPowerLookupTable.Entry(3000, 0.631)));

    public static volatile double SHOOTER_1_KP = 0.003;
    public static volatile double SHOOTER_1_KI = 0.00009;
    public static volatile double SHOOTER_1_KD = 0.0;
    public static volatile double SHOOTER_1_KF = 1.0;
    public static volatile double SHOOTER_2_KP = 0.003;
    public static volatile double SHOOTER_2_KI = 0.00009;
    public static volatile double SHOOTER_2_KD = 0.0;
    public static volatile double SHOOTER_2_KF = 1.0;
    public static volatile double MAX_I_ACCUM = 2000.0;
    public static volatile double LOWER_TARGET_RPM = 1000.0;
    public static volatile double HIGHER_TARGET_RPM = 2900.0;

    // public static volatile double HYSTERESIS_LOW_RPM = 200.0;
    // public static volatile double HYSTERESIS_HIGH_RPM = 0.0;

    private final List<ShotEntry> table = new ArrayList<>();

    private boolean enabled = false;
    private boolean higherPresetSelected = false;
    private double shooter1IntegralSum = 0.0;
    private double shooter2IntegralSum = 0.0;
    private double lastShooter1Rpm = Double.NaN;
    private double lastShooter2Rpm = Double.NaN;
    private double lastFeedforwardPower = 0.0;
    private double lastOutputPower = 0.0;
    private String lastRecordedText = "None yet (press X to record)";

    private boolean prevA = false, prevB = false, prevX = false, prevY = false;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // ShooterSubsystem shooter = ShooterSubsystem.tryCreateServoShooter(hardwareMap);
        EncoderDualShooterSubsystem shooter = EncoderDualShooterSubsystem.tryCreate(hardwareMap, false);
        if (shooter == null) {
            // telemetry.addLine("No shooter found. Check hardwareMap for CRServo 'shooter'.");
            telemetry.addData("Shooter hardware issue", EncoderDualShooterSubsystem.describeMissingHardware(hardwareMap));
            telemetry.update();
            waitForStart();
            return;
        }

        ElapsedTime loopTimer = new ElapsedTime();
        Intake intake = new Intake();
        // Loader loader = new Loader();

        try {
            shooter.stop();
            intake.init(hardwareMap);
            // loader.init(hardwareMap, telemetry);
            telemetry.addLine("Gamepad 1: A selects lower RPM, B selects higher RPM");
            telemetry.addLine("Left bumper stops shooter and feed");
            telemetry.addLine("X records RPM, Y shows recorded samples");
            telemetry.update();
            waitForStart();
            loopTimer.reset();

            // boolean loader_on_standby = true;

            while (opModeIsActive()) {
                double dt = Math.max(loopTimer.seconds(), 1e-4);
                loopTimer.reset();

                updateControls();

                // boolean shoot = gamepad1.left_trigger_pressed;

                double requestedRpm = enabled
                        ? (higherPresetSelected ? HIGHER_TARGET_RPM : LOWER_TARGET_RPM)
                        : 0.0;
                double targetRpm = Double.isFinite(requestedRpm) ? Math.max(0.0, requestedRpm) : 0.0;
                double shooter1Rpm = shooter.getMasterWheelRPM();
                double shooter2Rpm = shooter.getFollowerWheelRPM();
                double measuredRpm = (shooter1Rpm + shooter2Rpm) / 2.0;

                /*
                if (shoot) {
                    if (loader_on_standby) {
                        loader_on_standby = measuredRpm < targetRpm-HYSTERESIS_HIGH_RPM;
                    } else {
                        loader_on_standby = measuredRpm < targetRpm-HYSTERESIS_LOW_RPM;
                    }
                } else {
                    loader_on_standby = true;
                }
                loader.update(shoot, loader_on_standby);
                */
                lastFeedforwardPower = Range.clip(
                        FF_TABLE.interpolatePower(targetRpm, 0.0), 0.0, 1.0);

                boolean running = enabled && targetRpm > 0.0;
                double shooter1Power = 0.0;
                double shooter2Power = 0.0;
                if (running) {
                    double requestedLimit = MAX_I_ACCUM;
                    double integralLimit = Double.isFinite(requestedLimit)
                            ? Math.max(0.0, requestedLimit)
                            : 0.0;
                    shooter1Power = calculateMotorPower(
                            targetRpm, shooter1Rpm, dt, lastFeedforwardPower, integralLimit,
                            SHOOTER_1_KP, SHOOTER_1_KI, SHOOTER_1_KD, SHOOTER_1_KF, true);
                    shooter2Power = calculateMotorPower(
                            targetRpm, shooter2Rpm, dt, lastFeedforwardPower, integralLimit,
                            SHOOTER_2_KP, SHOOTER_2_KI, SHOOTER_2_KD, SHOOTER_2_KF, false);
                } else {
                    resetPidfState();
                }

                shooter.setOpenLoopPower(shooter1Power, shooter2Power);
                intake.setRunning(running);
                lastOutputPower = (Math.abs(shooter.getMasterPower())
                        + Math.abs(shooter.getFollowerPower())) / 2.0;

                if (gamepad1.x && !prevX && running) {
                    if (!Double.isFinite(measuredRpm)) {
                        lastRecordedText = "Encoder RPM unavailable";
                    } else {
                        recordEntry(targetRpm, measuredRpm);
                    }
                }
                prevX = gamepad1.x;

                if (gamepad1.y && !prevY) {
                    logAndShowTable();
                }
                prevY = gamepad1.y;

                telemetry.addData("Shooter 1 measured RPM", "%.1f", shooter1Rpm);
                telemetry.addData("Shooter 1 power", "%.3f", shooter.getMasterPower());
                telemetry.addData("Shooter 2 measured RPM", "%.1f", shooter2Rpm);
                telemetry.addData("Shooter 2 power", "%.3f", shooter.getFollowerPower());
                publishTelemetry(targetRpm, shooter1Rpm, shooter2Rpm, measuredRpm, running);
                telemetry.update();
            }
        } finally {
            intake.stopIntake();
            shooter.stop();
        }
    }

    private void updateControls() {
        boolean selectLower = gamepad1.a && !prevA;
        boolean selectHigher = gamepad1.b && !prevB;
        prevA = gamepad1.a;
        prevB = gamepad1.b;
        if (gamepad1.left_bumper) {
            enabled = false;
        } else if (selectLower != selectHigher) {
            if (!enabled || higherPresetSelected != selectHigher) {
                resetPidfState();
            }
            higherPresetSelected = selectHigher;
            enabled = true;
        }
    }

    private double calculateMotorPower(
            double targetRpm, double measuredRpm, double dt, double feedforwardPower,
            double integralLimit, double kp, double ki, double kd, double kf,
            boolean shooter1) {
        if (!Double.isFinite(measuredRpm)) {
            return Range.clip(feedforwardPower * finiteOr(kf, 1.0), 0.0, 1.0);
        }

        double error = targetRpm - measuredRpm;
        double integral = shooter1 ? shooter1IntegralSum : shooter2IntegralSum;
        integral = Range.clip(integral + error * dt, -integralLimit, integralLimit);
        double previousRpm = shooter1 ? lastShooter1Rpm : lastShooter2Rpm;
        double derivative = Double.isFinite(previousRpm) && dt > 0.0
                ? (previousRpm - measuredRpm) / dt
                : 0.0;
        if (shooter1) {
            shooter1IntegralSum = integral;
            lastShooter1Rpm = measuredRpm;
        } else {
            shooter2IntegralSum = integral;
            lastShooter2Rpm = measuredRpm;
        }

        double rawPower = feedforwardPower * finiteOr(kf, 1.0)
                + finiteOr(kp, 0.0) * error
                + finiteOr(ki, 0.0) * integral
                + finiteOr(kd, 0.0) * derivative;
        return Range.clip(rawPower, 0.0, 1.0);
    }

    private double finiteOr(double value, double fallback) {
        return Double.isFinite(value) ? value : fallback;
    }

    private void resetPidfState() {
        shooter1IntegralSum = 0.0;
        shooter2IntegralSum = 0.0;
        lastShooter1Rpm = Double.NaN;
        lastShooter2Rpm = Double.NaN;
    }

    private void recordEntry(double targetRpm, double measuredRpm) {
        table.removeIf(entry -> Math.abs(entry.targetRpm - targetRpm) < 0.01);
        table.add(new ShotEntry(targetRpm, measuredRpm));
        table.sort(Comparator.comparingDouble(e -> e.targetRpm));

        lastRecordedText = String.format(
                Locale.US, "Target %.2f RPM -> measured %.1f RPM", targetRpm, measuredRpm
        );
    }

    private void logAndShowTable() {
        table.sort(Comparator.comparingDouble(e -> e.targetRpm));
        StringBuilder sb = new StringBuilder("\nTarget RPM -> Measured RPM Table:\n");
        for (ShotEntry entry : table) {
            sb.append(String.format(
                    Locale.US, "  { %.2f, %.1f },\n", entry.targetRpm, entry.rpm
            ));
            RobotLog.i("ShotRpmTable: target=%.2f RPM, measured=%.1f RPM", entry.targetRpm, entry.rpm);
        }
        telemetry.addLine(sb.toString());
    }

    private void publishTelemetry(
            double targetRpm, double shooter1Rpm, double shooter2Rpm,
            double measuredRpm, boolean running) {
        telemetry.addData("Status", running ? "RUNNING" : "STOPPED");
        telemetry.addData("Target RPM", "%.2f", targetRpm);
        telemetry.addData("Measured RPM", Double.isFinite(measuredRpm)
                ? String.format(Locale.US, "%.1f", measuredRpm) : "Unavailable");
        telemetry.addData("Shooter Power", "%.3f", lastOutputPower);
        telemetry.addData("Shooter 1 PIDF Status", Double.isFinite(shooter1Rpm) ? "Enabled" : "Fallback (FF)");
        telemetry.addData("Shooter 2 PIDF Status", Double.isFinite(shooter2Rpm) ? "Enabled" : "Fallback (FF)");
        telemetry.addData("FF Power", "%.3f", lastFeedforwardPower);
        telemetry.addData("Shooter 1 PIDF", "P=%.6f I=%.6f D=%.9f F=%.3f",
                SHOOTER_1_KP, SHOOTER_1_KI, SHOOTER_1_KD, SHOOTER_1_KF);
        telemetry.addData("Shooter 2 PIDF", "P=%.6f I=%.6f D=%.9f F=%.3f",
                SHOOTER_2_KP, SHOOTER_2_KI, SHOOTER_2_KD, SHOOTER_2_KF);
        telemetry.addData("Entries Recorded", table.size());
        telemetry.addData("Last Recorded", lastRecordedText);

        for (int i = 0; i < table.size(); i++) {
            ShotEntry e = table.get(i);
            telemetry.addData(
                    String.format(Locale.US, "Table [%d]", i),
                    String.format(Locale.US, "Target %.2f RPM | measured %.1f RPM", e.targetRpm, e.rpm)
            );
        }
    }
}