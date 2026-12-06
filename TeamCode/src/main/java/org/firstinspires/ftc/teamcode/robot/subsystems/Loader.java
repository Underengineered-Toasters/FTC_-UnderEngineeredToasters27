package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Continuous-rotation loader servo, kept independent from the intake and transfer motors. */
@Config
public class Loader {
    public static volatile boolean OVERRIDE_ENABLED = false;
    public static volatile double REST_POWER = 0.0;
    public static volatile double ACTIVE_POWER = -0.8;
    public static volatile double SHOOT_POWER = -0.8;
    public static volatile double STANDBY_POWER = 0.8;

    private CRServo servo;
    private double power = REST_POWER;

    public void init(HardwareMap hardwareMap, Telemetry telemetry) {
        servo = hardwareMap.tryGet(CRServo.class, "loader");
        if (servo != null) setPower(REST_POWER);
        if (servo == null) {
            telemetry.addLine("Loader CRServo 'loader' not found in Robot Configuration");
            telemetry.update();
        }
    }

    /** Sets continuous-rotation servo power (-1.0 to 1.0). */
    public void setPower(double power) {
        this.power = Double.isFinite(power) ? Math.max(-1.0, Math.min(1.0, power)) : REST_POWER;
        if (servo != null) servo.setPower(this.power);
    }

    /** Maps trigger amount 0..1 to configured active speed. */
    public void setTrigger(double amount) {
        double clipped = Math.max(0.0, Math.min(1.0, amount));
        setPower(ACTIVE_POWER * clipped);
    }

    /** Compatibility for existing autonomous routines that request shoot/standby states. */
    public void update(boolean shoot, boolean standby) {
        if (!OVERRIDE_ENABLED || !shoot) {
            setPower(REST_POWER);
        } else {
            setPower(standby ? STANDBY_POWER : SHOOT_POWER);
        }
    }

    public double getPower() { return power; }
    public boolean isAvailable() { return servo != null; }
}
