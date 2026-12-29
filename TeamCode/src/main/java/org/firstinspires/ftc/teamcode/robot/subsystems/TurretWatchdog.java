package org.firstinspires.ftc.teamcode.robot.subsystems;

/** Latches a fault if a powered turret's encoder counts backwards or does not count at all. */
public final class TurretWatchdog {
    private static final double STALL_MIN_POWER = 0.10;
    /** A turret that sticks at low aiming power gets this much after BOOST_AFTER_SECONDS. */
    private static final double BOOST_POWER = 0.30;
    private static final double BOOST_AFTER_SECONDS = 0.3;
    private static final double STALL_SECONDS = 1.0;
    private static final int STALL_TICKS = 20;
    /** Large enough to ignore coasting after the turret reverses. */
    private static final int BACKWARDS_TICKS = 100;

    private String fault;
    private double direction;
    private int startTicks;
    private double startSeconds;

    /** Power to apply after {@link #check}: none after a fault, more if the turret is sticking. */
    public double output(double power, double seconds) {
        if (fault != null) return 0.0;
        boolean stuck = Math.abs(power) >= STALL_MIN_POWER
                && seconds - startSeconds >= BOOST_AFTER_SECONDS;
        return stuck ? Math.copySign(Math.max(Math.abs(power), BOOST_POWER), power) : power;
    }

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
            fault = "no encoder movement: turret is jammed, or check the encoder cable";
        }
        return fault;
    }
}
