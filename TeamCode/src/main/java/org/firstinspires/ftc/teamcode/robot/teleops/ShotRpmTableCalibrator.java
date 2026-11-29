package org.firstinspires.ftc.teamcode.robot.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.robot.subsystems.DualShooterSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.RpmPowerLookupTable;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * Calibration OpMode to build a Distance -> RPM lookup table using a baseline RPM -> Power
 * feedforward table and live-tunable PIDF gains.
 *
 * Controls (Gamepad 1):
 *  - A: Toggle shooter ON / OFF
 *  - B: Stop shooter & reset PIDF integrator
 *  - D-Pad Up / Down: Adjust TARGET_RPM by +/- 50 RPM
 *  - D-Pad Right / Left: Adjust DISTANCE by +/- 6 units (e.g., inches)
 *  - X: Record current (distance, measured RPM) entry into the table
 *  - Y: Print full sorted Distance -> RPM table to Logcat / Telemetry
 */
@Config
@TeleOp(name = "Shot RPM Table Calibrator", group = "Calibration")
public class ShotRpmTableCalibrator extends LinearOpMode {

    public static final class ShotEntry {
        public final double distance;
        public final double rpm;

        public ShotEntry(double distance, double rpm) {
            this.distance = distance;
            this.rpm = rpm;
        }
    }

    // Replace these entries with your measured baseline (rpm, power) pairs
    private static final RpmPowerLookupTable FF_TABLE = new RpmPowerLookupTable(List.of(
            new RpmPowerLookupTable.Entry(42.9,	0.05),
            new RpmPowerLookupTable.Entry(257.1,	0.1),
            new RpmPowerLookupTable.Entry(514.3,	0.15),
            new RpmPowerLookupTable.Entry(771.4,	0.2),
            new RpmPowerLookupTable.Entry(1071.4,	0.25),
            new RpmPowerLookupTable.Entry(1328.6,	0.3),
            new RpmPowerLookupTable.Entry(1585.7,	0.35),
            new RpmPowerLookupTable.Entry(1885.7,	0.4),
            new RpmPowerLookupTable.Entry(2142.9,	0.45),
            new RpmPowerLookupTable.Entry(2442.9,	0.5),
            new RpmPowerLookupTable.Entry(2742.9,	0.55),
            new RpmPowerLookupTable.Entry(3042.9,	0.6),
            new RpmPowerLookupTable.Entry(3257.1,	0.65),
            new RpmPowerLookupTable.Entry(3557.1,	0.7),
            new RpmPowerLookupTable.Entry(3814.3,	0.75),
            new RpmPowerLookupTable.Entry(4114.3,	0.8),
            new RpmPowerLookupTable.Entry(4371.4,	0.85),
            new RpmPowerLookupTable.Entry(4628.6,	0.9),
            new RpmPowerLookupTable.Entry(4885.7,	0.95),
            new RpmPowerLookupTable.Entry(5228.6,	1)));

    // Live-tunable variables in FTC Dashboard
    public static volatile double TARGET_RPM = 2000.0;
    public static volatile double DISTANCE = 48.0;
    public static volatile boolean USE_FF_TABLE = true;
    public static volatile boolean USE_PIDF = true;

    public static volatile double kP = 0.00025;
    public static volatile double kI = 0.0;
    public static volatile double kD = 0.00001;
    public static volatile double kF = 0.00035; // Fallback slope when USE_FF_TABLE is false or empty
    public static volatile double MAX_I_ACCUM = 2000.0;

    private final List<ShotEntry> table = new ArrayList<>();

    private boolean enabled = false;
    private double integralSum = 0.0;
    private double lastError = 0.0;
    private double lastFeedforwardPower = 0.0;
    private double lastOutputPower = 0.0;
    private String lastRecordedText = "None yet (press X to record)";

    private boolean prevA = false, prevB = false, prevX = false, prevY = false;
    private boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        DualShooterSubsystem shooter = DualShooterSubsystem.tryCreateServoShooter(hardwareMap);
        if (shooter == null) {
            telemetry.addLine("No shooter found. Check hardwareMap for CRServo 'shooter'.");
            telemetry.update();
            waitForStart();
            return;
        }

        ElapsedTime loopTimer = new ElapsedTime();

        try {
            shooter.stop();
            waitForStart();
            loopTimer.reset();

            while (opModeIsActive()) {
                double dt = Math.max(loopTimer.seconds(), 1e-4);
                loopTimer.reset();

                updateControls();

                double measuredRpm = shooter.getPrimaryRPM();
                double fallbackFf = kF * TARGET_RPM;
                double feedforwardPower = USE_FF_TABLE
                        ? FF_TABLE.interpolatePower(TARGET_RPM, fallbackFf)
                        : fallbackFf;
                lastFeedforwardPower = Range.clip(feedforwardPower, 0.0, 1.0);

                double commandPower = 0.0;
                if (enabled) {
                    if (USE_PIDF && Double.isFinite(measuredRpm)) {
                        double error = TARGET_RPM - measuredRpm;
                        integralSum = Range.clip(
                                integralSum + error * dt,
                                -MAX_I_ACCUM,
                                MAX_I_ACCUM
                        );
                        double derivative = (error - lastError) / dt;
                        lastError = error;

                        double rawPower = feedforwardPower
                                + (kP * error)
                                + (kI * integralSum)
                                + (kD * derivative);
                        commandPower = Range.clip(rawPower, 0.0, 1.0);
                    } else {
                        commandPower = lastFeedforwardPower;
                    }
                } else {
                    resetPidfState();
                }

                shooter.setOpenLoopPower(commandPower);
                lastOutputPower = commandPower;

                if (gamepad1.x && !prevX) {
                    recordEntry(DISTANCE, measuredRpm);
                }
                prevX = gamepad1.x;

                if (gamepad1.y && !prevY) {
                    logAndShowTable();
                }
                prevY = gamepad1.y;

                publishTelemetry(measuredRpm);
                telemetry.update();
            }
        } finally {
            shooter.stop();
        }
    }

    private void updateControls() {
        if (gamepad1.a && !prevA) {
            enabled = !enabled;
            if (!enabled) {
                resetPidfState();
            }
        }
        prevA = gamepad1.a;

        if (gamepad1.b && !prevB) {
            enabled = false;
            resetPidfState();
        }
        prevB = gamepad1.b;

        if (gamepad1.dpad_up && !prevUp) {
            TARGET_RPM = Math.max(0.0, TARGET_RPM + 50.0);
        }
        prevUp = gamepad1.dpad_up;

        if (gamepad1.dpad_down && !prevDown) {
            TARGET_RPM = Math.max(0.0, TARGET_RPM - 50.0);
        }
        prevDown = gamepad1.dpad_down;

        if (gamepad1.dpad_right && !prevRight) {
            DISTANCE = Math.max(0.0, DISTANCE + 6.0);
        }
        prevRight = gamepad1.dpad_right;

        if (gamepad1.dpad_left && !prevLeft) {
            DISTANCE = Math.max(0.0, DISTANCE - 6.0);
        }
        prevLeft = gamepad1.dpad_left;
    }

    private void resetPidfState() {
        integralSum = 0.0;
        lastError = 0.0;
    }

    private void recordEntry(double distance, double measuredRpm) {
        double rpmToStore = Double.isFinite(measuredRpm) ? measuredRpm : TARGET_RPM;
        table.removeIf(entry -> Math.abs(entry.distance - distance) < 0.01);
        table.add(new ShotEntry(distance, rpmToStore));
        table.sort(Comparator.comparingDouble(e -> e.distance));

        lastRecordedText = String.format(
                Locale.US, "dist=%.1f -> %.1f RPM", distance, rpmToStore
        );
    }

    private void logAndShowTable() {
        table.sort(Comparator.comparingDouble(e -> e.distance));
        StringBuilder sb = new StringBuilder("\nDistance -> RPM Table:\n");
        for (ShotEntry entry : table) {
            sb.append(String.format(
                    Locale.US, "  { %.2f, %.1f },\n", entry.distance, entry.rpm
            ));
            RobotLog.i("ShotRpmTable: dist=%.2f, rpm=%.1f", entry.distance, entry.rpm);
        }
        telemetry.addLine(sb.toString());
    }

    private void publishTelemetry(double measuredRpm) {
        telemetry.addData("Status", enabled ? "RUNNING" : "STOPPED (Press A)");
        telemetry.addData("Feedforward", USE_FF_TABLE ? "Lookup Table" : "Linear kF");
        telemetry.addData("PIDF", USE_PIDF ? "Enabled" : "Disabled");
        telemetry.addData("Distance", "%.2f", DISTANCE);
        telemetry.addData("Target RPM", "%.1f", TARGET_RPM);
        telemetry.addData("Measured RPM", Double.isFinite(measuredRpm)
                ? String.format(Locale.US, "%.1f", measuredRpm) : "Unavailable");
        telemetry.addData("FF Power", "%.3f", lastFeedforwardPower);
        telemetry.addData("Output Power", "%.3f", lastOutputPower);
        telemetry.addData("Gains", "P=%.5f I=%.5f D=%.5f kF=%.5f", kP, kI, kD, kF);
        telemetry.addData("Entries Recorded", table.size());
        telemetry.addData("Last Recorded", lastRecordedText);

        for (int i = 0; i < table.size(); i++) {
            ShotEntry e = table.get(i);
            telemetry.addData(
                    String.format(Locale.US, "Table [%d]", i),
                    String.format(Locale.US, "dist=%.2f | rpm=%.1f", e.distance, e.rpm)
            );
        }
    }
}