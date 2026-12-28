package org.firstinspires.ftc.teamcode.robot.subsystems;

/** Latches a fault if a powered turret's encoder counts backwards or does not count at all. */
public final class TurretWatchdog {
    private static final double STALL_MIN_POWER = 0.10;
    private static final double STALL_SECONDS = 0.75;
    private static final int STALL_TICKS = 20;
    /** Large enough to ignore coasting after the turret reverses. */
    private static final int BACKWARDS_TICKS = 100;

    private String fault;
    private double direction;
    private int startTicks;
    private double startSeconds;

    /** Returns the fault, or null while the encoder agrees with the motor. */
    public String check(double power, int ticks, double seconds) {
        if (fault != null) return fault;
        double sign = Math.signum(power);
        if (sign != direction) {
            direction = sign;
            startTicks = ticks;
            startSeconds = seconds;
            return null;
        }
        if (sign == 0.0) return null;
        double moved = (ticks - startTicks) * sign;
        if (moved <= -BACKWARDS_TICKS) {
            fault = "encoder counts backwards: flip Turret.ENCODER_REVERSED";
        } else if (moved >= STALL_TICKS || Math.abs(power) < STALL_MIN_POWER) {
            startTicks = ticks;
            startSeconds = seconds;
        } else if (seconds - startSeconds >= STALL_SECONDS) {
            fault = "encoder not counting: check its cable is in the turret motor's encoder port";
        }
        return fault;
    }
}
