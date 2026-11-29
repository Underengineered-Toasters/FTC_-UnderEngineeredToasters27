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
 * Calibration OpMode to build a Distance -> RPM lookup table using a baseline RPM -> Power
 * feedforward table and live-tunable PIDF gains.
 * TARGET_RPM can also be edited live in FTC Dashboard.
 *
 * Controls (Gamepad 1):
 *  - A: Toggle shooter, intake, and transfer ON / OFF
 *  - B: Stop shooter, intake, and transfer and reset the PIDF integrator
 *  - D-Pad Up / Down: Adjust target RPM by +/- 50
 *  - D-Pad Left / Right: Decrease / increase kP by 0.00001
 *  - Left / Right Bumper: Decrease / increase kI by 0.000001
 *  - Left / Right Trigger: Decrease / increase kD by 0.000001
 *  - Left / Right Stick Click: Decrease / increase kF by 0.000001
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
            new RpmPowerLookupTable.Entry(728.6,	0.2),
            new RpmPowerLookupTable.Entry(985.7,	0.25),
            new RpmPowerLookupTable.Entry(1200,	0.3),
            new RpmPowerLookupTable.Entry(1457.1,	0.35),
            new RpmPowerLookupTable.Entry(1757.1,	0.4),
            new RpmPowerLookupTable.Entry(2014.3,	0.45),
            new RpmPowerLookupTable.Entry(2314.3,	0.5),
            new RpmPowerLookupTable.Entry(2528.6,	0.55),
            new RpmPowerLookupTable.Entry(2828.6,	0.6),
            new RpmPowerLookupTable.Entry(3128.6,	0.65),
            new RpmPowerLookupTable.Entry(3385.7,	0.7),
            new RpmPowerLookupTable.Entry(3642.9,	0.75),
            new RpmPowerLookupTable.Entry(3900,	0.8),
            new RpmPowerLookupTable.Entry(4157.1,	0.85),
            new RpmPowerLookupTable.Entry(4371.4,	0.9),
            new RpmPowerLookupTable.Entry(4628.6,	0.95),
            new RpmPowerLookupTable.Entry(4885.7,	1)));

    private static final double DISTANCE = 45.0;
    private static final double KP_STEP = 0.00001;
    private static final double KI_STEP = 0.000001;
    private static final double KD_STEP = 0.000001;
    private static final double KF_STEP = 0.000001;
    private static final double DEFAULT_KF = 0.00035;
    private static final double TRIGGER_THRESHOLD = 0.5;

    // Live-tunable variables in FTC Dashboard
    public static volatile double TARGET_RPM = 0.0;
    public static volatile boolean USE_FF_TABLE = true;
    public static volatile boolean USE_PIDF = true;

    public static volatile double kP = 0.00025;
    public static volatile double kI = 0.0;
    public static volatile double kD = 0.00001;
    public static volatile double kF = DEFAULT_KF;
    public static volatile double MAX_I_ACCUM = 2000.0;

    private final List<ShotEntry> table = new ArrayList<>();

    private boolean enabled = false;
    private double integralSum = 0.0;
    private double lastError = 0.0;
    private double lastFeedforwardPower = 0.0;
    private double lastOutputPower = 0.0;
    private String lastRecordedText = "None yet (press X to record)";

    private boolean prevA = false, prevB = false, prevX = false, prevY = false;
    private boolean prevUp = false, prevDown = false;
    private boolean prevLeft = false, prevRight = false;
    private boolean prevLeftBumper = false, prevRightBumper = false;
    private boolean prevLeftTrigger = false, prevRightTrigger = false;
    private boolean prevLeftStickButton = false, prevRightStickButton = false;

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
            waitForStart();
            loopTimer.reset();

            while (opModeIsActive()) {
                double dt = Math.max(loopTimer.seconds(), 1e-4);
                loopTimer.reset();

                updateControls();

                double requestedRpm = TARGET_RPM;
                double targetRpm = Double.isFinite(requestedRpm) ? Math.max(0.0, requestedRpm) : 0.0;
                double measuredRpm = shooter.getPrimaryRPM();
                double feedforwardGain = kF;
                double feedforwardPower = 0.0;
                if (targetRpm > 0.0) {
                    if (USE_FF_TABLE && !FF_TABLE.isEmpty()) {
                        // Preserve the calibrated curve at the default gain and trim it with kF.
                        feedforwardPower = FF_TABLE.interpolatePower(targetRpm, 0.0)
                                + (feedforwardGain - DEFAULT_KF) * targetRpm;
                    } else {
                        feedforwardPower = feedforwardGain * targetRpm;
                    }
                }
                lastFeedforwardPower = Range.clip(feedforwardPower, 0.0, 1.0);

                double commandPower = 0.0;
                boolean running = enabled && targetRpm > 0.0;
                if (running) {
                    if (USE_PIDF && Double.isFinite(measuredRpm)) {
                        double error = targetRpm - measuredRpm;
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
                intake.setPower(running ? Intake.INTAKE_IN : Intake.INTAKE_STOP);
                intake.setTransferRunning(running);
                lastOutputPower = Math.abs(shooter.getMasterPower());

                if (gamepad1.x && !prevX) {
                    if (!Double.isFinite(measuredRpm)) {
                        lastRecordedText = "Encoder RPM unavailable";
                    } else {
                        recordEntry(DISTANCE, measuredRpm);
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
            TARGET_RPM = Math.max(0.0, TARGET_RPM + (up ? 50.0 : -50.0));
        }

        boolean decreaseP = gamepad1.dpad_left && !prevLeft;
        boolean increaseP = gamepad1.dpad_right && !prevRight;
        prevLeft = gamepad1.dpad_left;
        prevRight = gamepad1.dpad_right;
        if (increaseP != decreaseP) {
            kP = Math.max(0.0, kP + (increaseP ? KP_STEP : -KP_STEP));
        }

        boolean decreaseI = gamepad1.left_bumper && !prevLeftBumper;
        boolean increaseI = gamepad1.right_bumper && !prevRightBumper;
        prevLeftBumper = gamepad1.left_bumper;
        prevRightBumper = gamepad1.right_bumper;
        if (increaseI != decreaseI) {
            kI = Math.max(0.0, kI + (increaseI ? KI_STEP : -KI_STEP));
        }

        boolean leftTrigger = gamepad1.left_trigger > TRIGGER_THRESHOLD;
        boolean rightTrigger = gamepad1.right_trigger > TRIGGER_THRESHOLD;
        boolean decreaseD = leftTrigger && !prevLeftTrigger;
        boolean increaseD = rightTrigger && !prevRightTrigger;
        prevLeftTrigger = leftTrigger;
        prevRightTrigger = rightTrigger;
        if (increaseD != decreaseD) {
            kD = Math.max(0.0, kD + (increaseD ? KD_STEP : -KD_STEP));
        }

        boolean decreaseF = gamepad1.left_stick_button && !prevLeftStickButton;
        boolean increaseF = gamepad1.right_stick_button && !prevRightStickButton;
        prevLeftStickButton = gamepad1.left_stick_button;
        prevRightStickButton = gamepad1.right_stick_button;
        if (increaseF != decreaseF) {
            kF = Math.max(0.0, kF + (increaseF ? KF_STEP : -KF_STEP));
        }
    }

    private void resetPidfState() {
        integralSum = 0.0;
        lastError = 0.0;
    }

    private void recordEntry(double distance, double measuredRpm) {
        table.removeIf(entry -> Math.abs(entry.distance - distance) < 0.01);
        table.add(new ShotEntry(distance, measuredRpm));
        table.sort(Comparator.comparingDouble(e -> e.distance));

        lastRecordedText = String.format(
                Locale.US, "dist=%.1f -> %.1f RPM", distance, measuredRpm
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

    private void publishTelemetry(double targetRpm, double measuredRpm, boolean running) {
        telemetry.addData("Status", running ? "RUNNING" : "STOPPED");
        telemetry.addData("Target RPM", "%.2f", targetRpm);
        telemetry.addData("Distance", "%.2f", DISTANCE);
        telemetry.addData("Measured RPM", Double.isFinite(measuredRpm)
                ? String.format(Locale.US, "%.1f", measuredRpm) : "Unavailable");
        telemetry.addData("Shooter Power", "%.3f", lastOutputPower);
        telemetry.addData("Feedforward", USE_FF_TABLE ? "Lookup Table" : "Linear kF");
        telemetry.addData("PIDF", USE_PIDF && Double.isFinite(measuredRpm) ? "Enabled" : "Disabled");
        telemetry.addData("FF Power", "%.3f", lastFeedforwardPower);
        telemetry.addData("Gains", "P=%.5f I=%.6f D=%.6f kF=%.6f", kP, kI, kD, kF);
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