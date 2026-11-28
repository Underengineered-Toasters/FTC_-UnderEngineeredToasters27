package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.function.DoubleSupplier;

/** Open-loop shooter control through servo ports with optional hub encoder feedback. */
@Config
public final class DualShooterSubsystem {
    public static volatile double ENCODER_TICKS_PER_REV = ShooterEncoder.DEFAULT_TICKS_PER_REV;

    private final CRServo masterServo;

    private final DoubleSupplier primaryEncoderVelocity;

    private DualShooterSubsystem(CRServo masterServo,
                                 DoubleSupplier primaryEncoderVelocity) {
        this.masterServo = masterServo;
        this.primaryEncoderVelocity = primaryEncoderVelocity;
    }

    /** Returns null unless both shooter servos are configured. */
    public static DualShooterSubsystem tryCreateServoShooter(HardwareMap hardwareMap) {
        CRServo master = hardwareMap.tryGet(CRServo.class, "shooter");
        if (master == null) {
            return null;
        }
        return new DualShooterSubsystem(master,
                ShooterEncoder.findVelocity(hardwareMap, "shooterEncoder"));
    }

    /** Returns the primary motor's measured RPM, or NaN when feedback is unavailable. */
    public double getPrimaryRPM() {
        return motorRPM(primaryEncoderVelocity);
    }

    /** Returns the secondary motor's measured RPM, or NaN when feedback is unavailable. */

    private static double motorRPM(DoubleSupplier encoderVelocity) {
        double ticksPerRev = ENCODER_TICKS_PER_REV;
        if (!Double.isFinite(ticksPerRev) || ticksPerRev <= 0.0) {
            return Double.NaN;
        }
        return Math.abs(encoderVelocity.getAsDouble()) * 60.0 / ticksPerRev;
    }

    public void setOpenLoopPower(double power) {
        double clamped = Double.isFinite(power) ? Math.max(-1.0, Math.min(1.0, power)) : 0.0;
        if (masterServo != null) {
            masterServo.setPower(-clamped);
        }
    }

    public void stop() {
        setOpenLoopPower(0.0);
    }

    /** Returns the commanded power, or NaN when the first servo is missing. */
    public double getMasterPower() {
        return masterServo != null ? masterServo.getPower() : Double.NaN;
    }

    /** Returns the commanded power, or NaN when the second servo is missing. */
}
