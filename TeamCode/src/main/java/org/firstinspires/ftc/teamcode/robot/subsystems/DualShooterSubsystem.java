package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.robot.teleops.ShotRpmTableCalibrator;

import java.util.List;
import java.util.Locale;
import java.util.function.DoubleSupplier;

/**
 * Closed-loop PID + feedforward-table shooter subsystem driven through a CRServo port
 * with optional hub encoder velocity feedback.
 */
@Config
public final class DualShooterSubsystem {
    public static volatile double ENCODER_TICKS_PER_REV = ShooterEncoder.DEFAULT_TICKS_PER_REV;

    // Experiment 2 PID feedback gains (tunable live in FTC Dashboard)
    public static double kP = 0.0002;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double INTEGRAL_LIMIT = 500.0;

    public static volatile double MAX_I_ACCUM = 2000.0;

    private double lastFeedforwardPower = 0.0;

    private ElapsedTime loopTimer = new ElapsedTime();
    // Experiment 1 table: sorted ascending by wheel RPM -> { wheelRPM, motorPower }
    public static double[][] FEED_FORWARD_TABLE = {
            { 1500.0, 0.30 },
            { 2200.0, 0.45 },
            { 2800.0, 0.58 },
            { 3450.0, 0.72 }
    };
    private static final RpmPowerLookupTable FF_TABLE = new RpmPowerLookupTable(List.of(
            new RpmPowerLookupTable.Entry(0, 0.0),
            new RpmPowerLookupTable.Entry(2800, 0.594),
            new RpmPowerLookupTable.Entry(3000, 0.631)));
    // Experiment 3 table: sorted ascending by distance -> { distance, winningTargetRPM }
    public static double[][] DISTANCE_RPM_TABLE = {
            { 24.0, 2200.0 },
            { 48.0, 2800.0 },
            { 72.0, 3450.0 }
    };

    private final CRServo masterServo;
    private final DoubleSupplier primaryEncoderVelocity;
    private final ElapsedTime timer = new ElapsedTime();

    private double targetRPM = 0.0;
    private double integralSum = 0.0;
    private double lastError = 0.0;
    private double lastTime = 0.0;

    private DualShooterSubsystem(CRServo masterServo, DoubleSupplier primaryEncoderVelocity) {
        this.masterServo = masterServo;
        this.primaryEncoderVelocity = primaryEncoderVelocity;
        this.lastTime = timer.seconds();
    }

    /** Returns null unless the shooter servo is configured. */
    public static DualShooterSubsystem tryCreateServoShooter(HardwareMap hardwareMap) {
        CRServo master = hardwareMap.tryGet(CRServo.class, "shooter");
        if (master == null) {
            return null;
        }
        return new DualShooterSubsystem(
                master,
                ShooterEncoder.findVelocity(hardwareMap, "shooterEncoder"));
    }

    /** Interpolates baseline motor power from target RPM using FEED_FORWARD_TABLE. */
    public static double lookupFeedForwardPower(double rpm) {
        double[][] table = FEED_FORWARD_TABLE;
        if (table == null || table.length == 0 || !Double.isFinite(rpm) || rpm <= 0.0) {
            return 0.0;
        }
        if (table.length == 1 || rpm <= table[0][0]) {
            return clamp01(table[0][1]);
        }
        if (rpm >= table[table.length - 1][0]) {
            return clamp01(table[table.length - 1][1]);
        }

        for (int i = 1; i < table.length; i++) {
            double r1 = table[i][0];
            if (rpm <= r1) {
                double r0 = table[i - 1][0];
                double p0 = table[i - 1][1];
                double p1 = table[i][1];
                double span = r1 - r0;
                if (span <= 1e-9) {
                    return clamp01(p1);
                }
                double t = (rpm - r0) / span;
                return clamp01(p0 + t * (p1 - p0));
            }
        }
        return clamp01(table[table.length - 1][1]);
    }

    /** Interpolates target wheel RPM from distance using DISTANCE_RPM_TABLE. */
    public static double interpolateTargetRpm(double distance) {
        double[][] table = DISTANCE_RPM_TABLE;
        if (table == null || table.length == 0 || !Double.isFinite(distance)) {
            return 0.0;
        }
        if (table.length == 1 || distance <= table[0][0]) {
            return Math.max(0.0, table[0][1]);
        }
        if (distance >= table[table.length - 1][0]) {
            return Math.max(0.0, table[table.length - 1][1]);
        }

        for (int i = 1; i < table.length; i++) {
            double d1 = table[i][0];
            if (distance <= d1) {
                double d0 = table[i - 1][0];
                double r0 = table[i - 1][1];
                double r1 = table[i][1];
                double span = d1 - d0;
                if (span <= 1e-9) {
                    return Math.max(0.0, r1);
                }
                double t = (distance - d0) / span;
                return Math.max(0.0, r0 + t * (r1 - r0));
            }
        }
        return Math.max(0.0, table[table.length - 1][1]);
    }

    /** Sets the desired shooter RPM for closed-loop control. */
    public void setTargetRPM(double rpm) {
        if (!Double.isFinite(rpm) || rpm <= 0.0) {
            targetRPM = 0.0;
            integralSum = 0.0;
            lastError = 0.0;
            return;
        }
        targetRPM = rpm;
    }

    public double getTargetRPM() {
        return targetRPM;
    }
    public void updateV2(){
        double power = PowerCalc(loopTimer, targetRPM);
        loopTimer.reset();
        setOpenLoopPower(power);
    }
    /** Runs one closed-loop control step using FEED_FORWARD_TABLE + PID. */
    public void update() {
        double now = timer.seconds();
        double dt = now - lastTime;
        if (dt <= 0.001) {
            return;
        }
        lastTime = now;

        if (targetRPM <= 0.0) {
            masterServo.setPower(0.0);
            integralSum = 0.0;
            lastError = 0.0;
            return;
        }

        double feedforward = lookupFeedForwardPower(targetRPM);

        double ticksPerRev = ENCODER_TICKS_PER_REV;
        double currentRPM = getPrimaryRPM();
        if (!Double.isFinite(ticksPerRev) || ticksPerRev <= 0.0 || !Double.isFinite(currentRPM)) {
            masterServo.setPower(-feedforward);
            return;
        }

        double targetTicksPerSec = (targetRPM / 60.0) * ticksPerRev;
        double currentTicksPerSec = (currentRPM / 60.0) * ticksPerRev;
        double error = targetTicksPerSec - currentTicksPerSec;

        integralSum += error * dt;
        integralSum = Math.max(-INTEGRAL_LIMIT, Math.min(INTEGRAL_LIMIT, integralSum));

        double derivative = (error - lastError) / dt;
        double pidOutput = (kP * error) + (kI * integralSum) + (kD * derivative);

        double power = clamp01(feedforward + pidOutput);

        // Matches existing CRServo sign convention in setOpenLoopPower
        masterServo.setPower(-power);
        lastError = error;
    }

    /** Returns the primary encoder's measured RPM, or NaN when feedback is unavailable. */
    public double getPrimaryRPM() {
        double ticksPerRev = ENCODER_TICKS_PER_REV;
        if (!Double.isFinite(ticksPerRev) || ticksPerRev <= 0.0) {
            return Double.NaN;
        }
        double vel = primaryEncoderVelocity.getAsDouble();
        if (!Double.isFinite(vel)) {
            return Double.NaN;
        }
        return Math.abs(vel) * 60.0 / ticksPerRev;
    }

    /** Drives the shooter servo at a clamped open-loop power, clearing closed-loop target. */
    public void setOpenLoopPower(double power) {
        double clamped = Double.isFinite(power) ? Math.max(-1.0, Math.min(1.0, power)) : 0.0;
        targetRPM = 0.0;
        integralSum = 0.0;
        lastError = 0.0;
        lastTime = timer.seconds();
        masterServo.setPower(-clamped);
    }

    public void stop() {
        targetRPM = 0.0;
        integralSum = 0.0;
        lastError = 0.0;
        lastTime = timer.seconds();
        masterServo.setPower(0.0);
    }

    /** Returns the commanded servo power. */
    public double getMasterPower() {
        return masterServo.getPower();
    }

    private static double clamp01(double value) {
        return Double.isFinite(value) ? Math.max(0.0, Math.min(1.0, value)) : 0.0;
    }
    public double CalculateTargetRpmFromDist(double dist){
        //target rpm
        return 0.68381*dist*dist-47.89031*dist+4076.28634;
        //measured RPM average
        //return 0.390709*dist*dist-27.19924*dist+3605.15792;
    }

    private double lastMeasuredRpm = Double.NaN;
    private double PowerCalc(ElapsedTime loopTimer, double targetRpm){
        double dt = Math.max(loopTimer.seconds(), 1e-4);
        loopTimer.reset();

        double measuredRpm = getPrimaryRPM();
        lastFeedforwardPower = Range.clip(
                FF_TABLE.interpolatePower(targetRpm, 0.0), 0.0, 1.0);

        double commandPower = 0.0;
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
                    + (kP * error)
                    + (kI * integralSum)
                    + (kD * derivative);
            commandPower = Range.clip(rawPower, 0.0, 1.0);
        } else {
            integralSum = 0.0;
            lastMeasuredRpm = Double.NaN;
            commandPower = lastFeedforwardPower;
        }

        return commandPower;
    }

}

