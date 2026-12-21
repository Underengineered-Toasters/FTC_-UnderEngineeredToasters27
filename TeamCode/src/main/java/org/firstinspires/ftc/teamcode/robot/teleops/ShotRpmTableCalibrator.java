package org.firstinspires.ftc.teamcode.robot.teleops;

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
// import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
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
 *  - A: Run shooter, intake, and transfer at the lower RPM preset
 *  - B: Run shooter, intake, and transfer at the higher RPM preset
 *  - Left bumper: Stop shooter, intake, and transfer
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
            new RpmPowerLookupTable.Entry(0, 0.0),
            new RpmPowerLookupTable.Entry(2800, 0.594),
            new RpmPowerLookupTable.Entry(3000, 0.631)));

    public static volatile double KP = 0.0002;
    public static volatile double KI = 0.0;
    public static volatile double KD = 0.0;
    public static volatile double MAX_I_ACCUM = 2000.0;
    public static volatile double LOWER_TARGET_RPM = 1000.0;
    public static volatile double HIGHER_TARGET_RPM = 2900.0;

    // public static volatile double HYSTERESIS_LOW_RPM = 200.0;
    // public static volatile double HYSTERESIS_HIGH_RPM = 0.0;

    private final List<ShotEntry> table = new ArrayList<>();

    private boolean enabled = false;
    private boolean higherPresetSelected = false;
    private double integralSum = 0.0;
    private double lastMeasuredRpm = Double.NaN;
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
        // Intake intake = new Intake();
        // Loader loader = new Loader();

        try {
            shooter.stop();
            // intake.init(hardwareMap);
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
                // double measuredRpm = shooter.getPrimaryRPM();
                double measuredRpm = shooter.getCurrentWheelRPM();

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

                double commandPower = 0.0;
                boolean running = enabled && targetRpm > 0.0;
                if (running) {
                    if (Double.isFinite(measuredRpm)) {
                        double error = targetRpm - measuredRpm;
                        double requestedLimit = MAX_I_ACCUM;
                        double integralLimit = Double.isFinite(requestedLimit)
                                ? Math.max(0.0, requestedLimit)
                                : 0.0;
                        integralSum = Range.clip(
                                integralSum + error * dt,
                                -integralLimit,
                                integralLimit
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
                // intake.setPower(running ? Intake.INTAKE_IN : Intake.INTAKE_STOP);
                // intake.setTransferRunning(running);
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
            // intake.setTransferRunning(false);
            // intake.stopIntake();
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
        telemetry.addData("Gains", "P=%.6f I=%.6f D=%.9f", KP, KI, KD);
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
