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
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.RpmPowerLookupTable;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * Calibration OpMode to compare target and measured RPM using fixed PID gains and a feedforward table.
 * TARGET_RPM can also be edited live in FTC Dashboard.
 *
 * Controls (Gamepad 1):
 *  - A: Toggle shooter, intake, and transfer ON / OFF
 *  - B: Stop shooter, intake, and transfer and reset the PIDF integrator
 *  - D-Pad Up / Down: Adjust target RPM by +/- 10
 *  - X: Record current (target RPM, measured RPM) entry into the table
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
            new RpmPowerLookupTable.Entry(42.9, 0.05),
            new RpmPowerLookupTable.Entry(257.1, 0.1),
            new RpmPowerLookupTable.Entry(514.3, 0.15),
            new RpmPowerLookupTable.Entry(728.6, 0.2),
            new RpmPowerLookupTable.Entry(985.7, 0.25),
            new RpmPowerLookupTable.Entry(1200, 0.3),
            new RpmPowerLookupTable.Entry(1457.1, 0.35),
            new RpmPowerLookupTable.Entry(1757.1, 0.4),
            new RpmPowerLookupTable.Entry(2014.3, 0.45),
            new RpmPowerLookupTable.Entry(2314.3, 0.5),
            new RpmPowerLookupTable.Entry(2528.6, 0.55),
            new RpmPowerLookupTable.Entry(2828.6, 0.6),
            new RpmPowerLookupTable.Entry(3128.6, 0.65),
            new RpmPowerLookupTable.Entry(3385.7, 0.7),
            new RpmPowerLookupTable.Entry(3642.9, 0.75),
            new RpmPowerLookupTable.Entry(3900, 0.8),
            new RpmPowerLookupTable.Entry(4157.1, 0.85),
            new RpmPowerLookupTable.Entry(4371.4, 0.9),
            new RpmPowerLookupTable.Entry(4628.6, 0.95),
            new RpmPowerLookupTable.Entry(4885.7, 1)));

    private static final double KP = 0.00005;
    private static final double KI = 0.000003;
    private static final double KD = 0.00002;
    private static final double KF = 0.000345;
    private static final double TABLE_REFERENCE_KF = 0.00035;
    private static final double MAX_I_ACCUM = 2000.0;

    public static volatile double TARGET_RPM = 0.0;

    private final List<ShotEntry> table = new ArrayList<>();

    private boolean enabled = false;
    private double integralSum = 0.0;
    private double lastMeasuredRpm = Double.NaN;
    private double lastFeedforwardPower = 0.0;
    private double lastOutputPower = 0.0;
    private String lastRecordedText = "None yet (press X to record)";

    private boolean prevA = false, prevB = false, prevX = false, prevY = false;
    private boolean prevUp = false, prevDown = false;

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
        Intake intake = new Intake();

        try {
            shooter.stop();
            intake.init(hardwareMap);
            telemetry.addLine("Gamepad 1: A toggles shooter and feed, B stops");
            telemetry.addLine("D-pad Up/Down: target RPM +/-10");
            telemetry.addLine("X records RPM, Y shows recorded samples");
            telemetry.update();
            waitForStart();
            loopTimer.reset();

            while (opModeIsActive()) {
                double dt = Math.max(loopTimer.seconds(), 1e-4);
                loopTimer.reset();

                updateControls();

                double requestedRpm = TARGET_RPM;
                double targetRpm = Double.isFinite(requestedRpm) ? Math.max(0.0, requestedRpm) : 0.0;
                double measuredRpm = shooter.getPrimaryRPM();
                double feedforwardPower = targetRpm > 0.0
                        ? FF_TABLE.interpolatePower(targetRpm, 0.0)
                                + (KF - TABLE_REFERENCE_KF) * targetRpm
                        : 0.0;
                lastFeedforwardPower = Range.clip(feedforwardPower, 0.0, 1.0);

                double commandPower = 0.0;
                boolean running = enabled && targetRpm > 0.0;
                if (running) {
                    if (Double.isFinite(measuredRpm)) {
                        double error = targetRpm - measuredRpm;
                        integralSum = Range.clip(
                                integralSum + error * dt,
                                -MAX_I_ACCUM,
                                MAX_I_ACCUM
                        );
                        // Use measured speed so a target change does not create a derivative spike.
                        double derivative = Double.isFinite(lastMeasuredRpm)
                                ? (lastMeasuredRpm - measuredRpm) / dt
                                : 0.0;
                        lastMeasuredRpm = measuredRpm;

                        double rawPower = lastFeedforwardPower
                                + (KP * error)
                                + (KI * integralSum)
                                + (KD * derivative);
                        commandPower = Range.clip(rawPower, 0.0, 1.0);
                    } else {
                        resetPidfState();
                        commandPower = lastFeedforwardPower;
                    }
                } else {
                    resetPidfState();
                }

                shooter.setOpenLoopPower(commandPower);
                intake.setPower(running ? Intake.INTAKE_IN : Intake.INTAKE_STOP);
                intake.setTransferRunning(running);
                lastOutputPower = Math.abs(shooter.getMasterPower());

                if (gamepad1.x && !prevX) {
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

                publishTelemetry(targetRpm, measuredRpm, running);
                telemetry.update();
            }
        } finally {
            intake.setTransferRunning(false);
            intake.stopIntake();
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

        boolean up = gamepad1.dpad_up && !prevUp;
        boolean down = gamepad1.dpad_down && !prevDown;
        prevUp = gamepad1.dpad_up;
        prevDown = gamepad1.dpad_down;

        if (up != down) {
            TARGET_RPM = Math.max(0.0, TARGET_RPM + (up ? 10.0 : -10.0));
        }
    }

    private void resetPidfState() {
        integralSum = 0.0;
        lastMeasuredRpm = Double.NaN;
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

    private void publishTelemetry(double targetRpm, double measuredRpm, boolean running) {
        telemetry.addData("Status", running ? "RUNNING" : "STOPPED");
        telemetry.addData("Target RPM", "%.2f", targetRpm);
        telemetry.addData("Measured RPM", Double.isFinite(measuredRpm)
                ? String.format(Locale.US, "%.1f", measuredRpm) : "Unavailable");
        telemetry.addData("Shooter Power", "%.3f", lastOutputPower);
        telemetry.addData("PIDF", Double.isFinite(measuredRpm) ? "Enabled" : "Disabled");
        telemetry.addData("FF Power", "%.3f", lastFeedforwardPower);
        telemetry.addData("Gains", "P=%.5f I=%.6f D=%.6f F=%.6f", KP, KI, KD, KF);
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