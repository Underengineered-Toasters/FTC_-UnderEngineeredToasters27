package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.DoubleSupplier;

/**
 * Closed-loop PID + feedforward-table shooter subsystem driven through a CRServo port
 * with optional hub encoder velocity feedback.
 */
@Config
public final class ShooterSubsystem {
    public static volatile double ENCODER_TICKS_PER_REV = ShooterEncoder.DEFAULT_TICKS_PER_REV;

    private final CRServo masterServo;
    private final DoubleSupplier primaryEncoderVelocity;
    private final ElapsedTime timer = new ElapsedTime();

    private ShooterSubsystem(CRServo masterServo, DoubleSupplier primaryEncoderVelocity) {
        this.masterServo = masterServo;
        this.primaryEncoderVelocity = primaryEncoderVelocity;
    }

    /** Returns null unless the shooter servo is configured. */
    public static ShooterSubsystem tryCreateServoShooter(HardwareMap hardwareMap) {
        CRServo master = hardwareMap.tryGet(CRServo.class, "shooter");
        if (master == null) {
            return null;
        }
        return new ShooterSubsystem(
                master,
                ShooterEncoder.findVelocity(hardwareMap, "shooterEncoder"));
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
        masterServo.setPower(-clamped);
    }

    public void stop() {
        masterServo.setPower(0.0);
    }

    /** Returns the commanded servo power. */
    public double getMasterPower() {
        return masterServo.getPower();
    }

    private static double clamp01(double value) {
        return Double.isFinite(value) ? Math.max(0.0, Math.min(1.0, value)) : 0.0;
    }
}