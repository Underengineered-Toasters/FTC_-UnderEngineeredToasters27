package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/** Positional loader servo, kept independent from the intake and transfer motors. */
@Config
public class Loader {
    public static volatile boolean OVERRIDE_ENABLED = false;
    public static volatile double REST_POSITION = 0.0;
    public static volatile double ACTIVE_POSITION = 1.0;
    public static volatile double SHOOT_POSITION = 0.8;
    public static volatile double STANDBY_POSITION = 0.8;

    private Servo servo;
    private double position = REST_POSITION;

    public void init(HardwareMap hardwareMap) {
        servo = hardwareMap.tryGet(Servo.class, "loader");
        if (servo != null) setPosition(REST_POSITION);
    }

    /** Sets absolute servo position (0.0 to 1.0). */
    public void setPosition(double position) {
        this.position = Math.max(0.0, Math.min(1.0, position));
        if (servo != null) servo.setPosition(this.position);
    }

    /** Maps trigger amount 0..1 across configured rest and active positions. */
    public void setTrigger(double amount) {
        double clipped = Math.max(0.0, Math.min(1.0, amount));
        setPosition(REST_POSITION + (ACTIVE_POSITION - REST_POSITION) * clipped);
    }

    /** Compatibility for existing autonomous routines that request shoot/standby states. */
    public void update(boolean shoot, boolean standby) {
        if (!OVERRIDE_ENABLED || !shoot) {
            setPosition(REST_POSITION);
        } else {
            setPosition(standby ? STANDBY_POSITION : SHOOT_POSITION);
        }
    }

    public double getPosition() { return position; }
    public boolean isAvailable() { return servo != null; }
}
