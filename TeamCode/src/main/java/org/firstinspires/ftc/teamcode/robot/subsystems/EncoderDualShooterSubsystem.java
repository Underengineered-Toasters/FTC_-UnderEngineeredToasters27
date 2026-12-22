package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
public class EncoderDualShooterSubsystem {
    private final DcMotorEx masterMotor;
    private final DcMotorEx followerMotor;
    private final ElapsedTime timer;

    // --- goBILDA 5203 (1:1 6000 RPM bare motor) ---
    public static final double TICKS_PER_REV = ShooterEncoder.DEFAULT_TICKS_PER_REV;
    public static final double MAX_MOTOR_RPM = 6000.0;

    // --- PULLEY / BELT RATIO ---
    // If driving 1:1 (same size pulleys), keep at 1.0.
    // If motor pulley has 30 teeth and wheel pulley has 15 teeth, ratio is (30.0 / 15.0) = 2.0 (speed-up).
    public static double GEAR_RATIO_WHEEL_OVER_MOTOR = 1.0;

    // PLACEHOLDER PIDF gains: tune on the robot with the flywheel unloaded first.
    public static double kF = 0.0 / ((MAX_MOTOR_RPM / 60.0) * TICKS_PER_REV);
    public static double kP = 0.0;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kfScale = 1.0;

    private double targetWheelRPM = 0.0;
    private double lastError = 0.0;
    private double integralSum = 0.0;
    private double lastTime = 0.0;

    // These values are coming from the Open Loop Power test
    // Sorted ascending by wheel RPM: { wheelRPM, motorPower }
    private static final double[][] FEED_FORWARD_TABLE = {
            { 2200.0, 0.50 },
            { 2800.0, 0.65 },
            { 3400.0, 0.80 }
    };

    public void setTuningGains(double p, double i, double d, double ffScale) {
        kP = p;
        kI = i;
        kD = d;
        kfScale = ffScale;
    }

    public static EncoderDualShooterSubsystem tryCreate(HardwareMap hardwareMap, boolean reverse) {
        if (describeMissingHardware(hardwareMap) != null) {
            return null;
        }
        String masterName = hardwareMap.tryGet(DcMotorEx.class, "shooter1") != null
                ? "shooter1" : "shooter";
        return new EncoderDualShooterSubsystem(hardwareMap, masterName, "shooter2", reverse);
    }

    /**
     * Explains why {@link #tryCreate} would return null for this configuration.
     * @return null if both shooter motors are configured correctly, otherwise the reason.
     */
    public static String describeMissingHardware(HardwareMap hardwareMap) {
        for (String name : new String[] { "shooter1", "shooter", "shooter2" }) {
            if (hardwareMap.tryGet(CRServo.class, name) != null) {
                return "'" + name + "' is configured as a CRServo; configure it as a DC motor";
            }
        }
        if (hardwareMap.tryGet(DcMotorEx.class, "shooter1") == null
                && hardwareMap.tryGet(DcMotorEx.class, "shooter") == null) {
            return "No DC motor named 'shooter1' (or 'shooter'). Configured motors: "
                    + hardwareMap.getAllNames(DcMotor.class);
        }
        if (hardwareMap.tryGet(DcMotorEx.class, "shooter2") == null) {
            return "No DC motor named 'shooter2'. Configured motors: "
                    + hardwareMap.getAllNames(DcMotor.class);
        }
        return null;
    }

    public EncoderDualShooterSubsystem(HardwareMap hardwareMap, String motor1Name, String motor2Name) {
        this(hardwareMap, motor1Name, motor2Name, false);
    }

    public EncoderDualShooterSubsystem(HardwareMap hardwareMap, String motor1Name, String motor2Name,
                                boolean reverse) {
        masterMotor = hardwareMap.get(DcMotorEx.class, motor1Name);
        followerMotor = hardwareMap.get(DcMotorEx.class, motor2Name);

        masterMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        masterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        followerMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        followerMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        masterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        followerMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        setReverse(reverse);
        timer = new ElapsedTime();
    }

    public void setReverse(boolean reverse) {
        // The belted motors face opposite ways. Reverse both directions together.
        DcMotorSimple.Direction masterDirection = reverse
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
        masterMotor.setDirection(masterDirection);
        followerMotor.setDirection(masterDirection.inverted());
    }

    /**
     * @param wheelRPM The desired RPM of the 72mm shooter wheel.
     */
    public void setTargetRPM(double wheelRPM) {
        double gearRatio = GEAR_RATIO_WHEEL_OVER_MOTOR;
        if (!Double.isFinite(wheelRPM) || !Double.isFinite(gearRatio) || gearRatio <= 0.0) {
            targetWheelRPM = 0.0;
            return;
        }

        double maxWheelRPM = MAX_MOTOR_RPM * gearRatio;
        targetWheelRPM = Math.max(0.0, Math.min(maxWheelRPM, wheelRPM));
    }

    public void update() {
        double currentTime = timer.seconds();
        double dt = currentTime - lastTime;
        if (dt <= 0.001) return;

        // Target motor shaft RPM = wheel RPM / gear ratio
        double gearRatio = GEAR_RATIO_WHEEL_OVER_MOTOR;
        if (!Double.isFinite(gearRatio) || gearRatio <= 0.0) {
            stop();
            return;
        }

        double targetMotorRPM = Math.min(targetWheelRPM / gearRatio, MAX_MOTOR_RPM);

        // Current motor speed from master encoder
        double currentMotorTicksPerSec = Math.abs(masterMotor.getVelocity());
        double targetMotorTicksPerSec = (targetMotorRPM / 60.0) * TICKS_PER_REV;

        double error = targetMotorTicksPerSec - currentMotorTicksPerSec;

        // PID Loop
        integralSum += error * dt;
        integralSum = Math.max(-500.0, Math.min(500.0, integralSum));
        double derivative = (error - lastError) / dt;
        double feedforward = targetMotorTicksPerSec * kF * kfScale;
        double pidOutput = (kP * error) + (kI * integralSum) + (kD * derivative);
        double motorPower = Math.max(0.0, Math.min(1.0, feedforward + pidOutput));

        if (targetWheelRPM == 0.0) {
            masterMotor.setPower(0.0);
            followerMotor.setPower(0.0);
            integralSum = 0.0;
        } else {
            // Send the exact same power to both belted motors simultaneously
            masterMotor.setPower(motorPower);
            followerMotor.setPower(motorPower);
        }

        lastError = error;
        lastTime = currentTime;
    }

    /**
     * Drives both belted motors at the same raw power, bypassing the PIDF loop.
     * Clears any closed-loop target; do not call {@link #update()} while using this.
     */
    public void setOpenLoopPower(double power) {
        setOpenLoopPower(power, power);
    }

    /** Drives the two belted motors independently at raw power, bypassing closed-loop update(). */
    public void setOpenLoopPower(double masterPower, double followerPower) {
        double clampedMaster = clampPower(masterPower);
        double clampedFollower = clampPower(followerPower);
        targetWheelRPM = 0.0;
        integralSum = 0.0;
        lastError = 0.0;
        lastTime = timer.seconds();
        masterMotor.setPower(clampedMaster);
        followerMotor.setPower(clampedFollower);
    }

    private double clampPower(double power) {
        return Double.isFinite(power) ? Math.max(-1.0, Math.min(1.0, power)) : 0.0;
    }

    public void stop() {
        setOpenLoopPower(0.0);
    }

    public double getMasterWheelRPM() {
        return motorVelocityToWheelRPM(masterMotor);
    }

    public double getFollowerWheelRPM() {
        return motorVelocityToWheelRPM(followerMotor);
    }

    public double getCurrentWheelRPM() {
        return (getMasterWheelRPM() + getFollowerWheelRPM()) / 2.0;
    }

    public double getMasterPower() {
        return masterMotor.getPower();
    }

    public double getFollowerPower() {
        return followerMotor.getPower();
    }

    private double motorVelocityToWheelRPM(DcMotorEx motor) {
        return (Math.abs(motor.getVelocity()) / TICKS_PER_REV)
                * 60.0
                * GEAR_RATIO_WHEEL_OVER_MOTOR;
    }

    public double getTargetWheelRPM() {
        return targetWheelRPM;
    }

    public boolean isReadyToShoot(double toleranceRPM) {
        return targetWheelRPM > 0.0
                && toleranceRPM >= 0.0
                && Math.abs(getMasterWheelRPM() - targetWheelRPM) <= toleranceRPM
                && Math.abs(getFollowerWheelRPM() - targetWheelRPM) <= toleranceRPM;
    }

    private double lookupFeedForwardPower(double wheelRpm) {
        if (wheelRpm <= 0.0) return 0.0;
        double[][] table = FEED_FORWARD_TABLE;
        if (table == null || table.length == 0) return 0.0;
        if (table.length == 1 || wheelRpm <= table[0][0]) return table[0][1] * kfScale;
        if (wheelRpm >= table[table.length - 1][0]) return table[table.length - 1][1] * kfScale;

        for (int i = 1; i < table.length; i++) {
            if (table[i][0] >= wheelRpm) {
                double x0 = table[i - 1][0];
                double x1 = table[i][0];
                double y0 = table[i - 1][1];
                double y1 = table[i][1];
                double t = (wheelRpm - x0) / (x1 - x0);
                return (y0 + t * (y1 - y0)) * kfScale;
            }
        }
        return table[table.length - 1][1] * kfScale;
    }
}