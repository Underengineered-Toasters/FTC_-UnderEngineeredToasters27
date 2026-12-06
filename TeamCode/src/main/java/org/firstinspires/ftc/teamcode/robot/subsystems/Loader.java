package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Positional loader servo, kept independent from the intake and transfer motors. */
@Config
public class Loader {
    public static volatile boolean OVERRIDE_ENABLED = false;
    public static volatile double REST_POSITION = 0.0;
    public static volatile double ACTIVE_POSITION = 1.0;
    public static volatile double SHOOT_POSITION = 0.8;
    public static volatile double STANDBY_POSITION = 0.8;

    private CRServo servo;
    private double position = REST_POSITION;

    public void init(HardwareMap hardwareMap, Telemetry telemetry) {
        servo = hardwareMap.tryGet(CRServo.class, "loader");
        if (servo != null) setPower(REST_POSITION);
        if (servo == null) {
            telemetry.addLine("Did not find servo for loader");
        }
    }

    /** Sets absolute servo position (0.0 to 1.0). */
    public void setPower(double position) {
        if (servo != null) servo.setPower(1);
    }

    /** Maps trigger amount 0..1 across configured rest and active positions. */
    public void setTrigger(double amount) {
        double clipped = Math.max(0.0, Math.min(1.0, amount));
        setPower(REST_POSITION + (ACTIVE_POSITION - REST_POSITION) * clipped);
    }

    /** Compatibility for existing autonomous routines that request shoot/standby states. */
    public void update(boolean shoot, boolean standby) {
        if (!OVERRIDE_ENABLED || !shoot) {
            setPower(REST_POSITION);
        } else {
            setPower(standby ? STANDBY_POSITION : SHOOT_POSITION);
        }
    }

    private static double clamp01(double value) {
        return Double.isFinite(value) ? Math.max(0.0, Math.min(1.0, value)) : 0.0;
    }

    public double getPosition() { return position; }
    public boolean isAvailable() { return servo != null; }
}
