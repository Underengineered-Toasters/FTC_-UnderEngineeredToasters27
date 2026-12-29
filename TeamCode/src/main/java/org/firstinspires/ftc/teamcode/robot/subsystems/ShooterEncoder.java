package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.function.DoubleSupplier;

/** Reads hub encoder velocity without commanding motor power. */
final class ShooterEncoder {
    static final double DEFAULT_TICKS_PER_REV = 28.0;

    private ShooterEncoder() {
    }

    static DoubleSupplier findVelocity(HardwareMap hardwareMap, String name) {
        DcMotorEx encoder = hardwareMap.tryGet(DcMotorEx.class, name);
        return encoder != null ? encoder::getVelocity : () -> Double.NaN;
    }
}
