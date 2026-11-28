package org.firstinspires.ftc.teamcode.robot;

import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.messages.KinematicsModel;

public class DualShooterKinematics {
    // Gravitational constant in inches/second^2 (32.174 ft/s^2 * 12)
    public static final double GRAVITY_IN_PER_SEC2 = 386.089;

    // --- Heights & Launch Angle ---
    public static final double TARGET_HIVE_HEIGHT_INCHES =
            6.062177 + 10.7275 + 42.7725; // 59.562177 in
    public static final double SHOOTER_HEIGHT_INCHES = 12.73;
    public static final double DELTA_Y_INCHES =
            TARGET_HIVE_HEIGHT_INCHES - SHOOTER_HEIGHT_INCHES;

    public static final double LAUNCH_ANGLE_DEG = 60.0;

    // --- Flywheel Geometry ---
    public static final double WHEEL_DIAMETER_INCHES = 72.0 / 25.4;
    public static final double WHEEL_RADIUS_INCHES = WHEEL_DIAMETER_INCHES / 2.0;

    // Effective ball-speed transfer factor; tune from measured shots, not PIDF.
    // Values below 1.0 mean the ball leaves slower than the wheel surface speed.
    public static double SLIP_FACTOR = 1.0;

    // Dashboard tuning multiplier for model mismatch (compression, launch angle, and game-piece effects).
    // Start at 1.0 and adjust from observed shots. This scales calculated target RPM.
    public static double RPM_CALIBRATION_MULTIPLIER = 1.0;

    /**
     * @param horizontalDistanceInches distance from shooter exit to target opening
     * @return ball exit speed in inches/second, or zero for invalid/impossible geometry
     */
    public static double calculateExitVelocity(double horizontalDistanceInches) {
        return calculateExitVelocity(
                horizontalDistanceInches,
                SHOOTER_HEIGHT_INCHES,
                TARGET_HIVE_HEIGHT_INCHES,
                LAUNCH_ANGLE_DEG
        );
    }

    /** Calculates launch speed using measured shooter and target heights. */
    public static double calculateExitVelocity(
            double horizontalDistanceInches,
            double shooterHeightInches,
            double targetHeightInches
    ) {
        return calculateExitVelocity(
                horizontalDistanceInches,
                shooterHeightInches,
                targetHeightInches,
                LAUNCH_ANGLE_DEG
        );
    }

    /** Calculates launch speed using the given horizontal range and launch angle. */
    public static double calculateExitVelocity(
            double horizontalDistanceInches,
            double shooterHeightInches,
            double targetHeightInches,
            double launchAngleDegrees
    ) {
        if (!Double.isFinite(horizontalDistanceInches)
                || horizontalDistanceInches <= 0.0
                || !Double.isFinite(shooterHeightInches)
                || !Double.isFinite(targetHeightInches)
                || !Double.isFinite(launchAngleDegrees)
                || launchAngleDegrees <= 0.0
                || launchAngleDegrees >= 90.0) {
            return 0.0;
        }

        double deltaYInches = targetHeightInches - shooterHeightInches;
        double thetaRad = Math.toRadians(launchAngleDegrees);
        double denominator = 2.0
                * (horizontalDistanceInches * Math.tan(thetaRad) - deltaYInches);

        if (denominator <= 0.0) {
            return 0.0;
        }

        double insideSqrt = GRAVITY_IN_PER_SEC2 / denominator;
        return (horizontalDistanceInches / Math.cos(thetaRad)) * Math.sqrt(insideSqrt);
    }

    /** Calculates raw physics-derived flywheel RPM before empirical correction. */
    public static double getUncalibratedTargetRPM(KinematicsModel model) {
        if (model == null) {
            return 0.0;
        }
        double horizontalDistance = Math.max(
                0.0,
                model.getHorizontalDistanceInches()
                        - model.getShooterOffsetTowardHiveInches()
        );
        double launchSpeed = calculateExitVelocity(
                horizontalDistance,
                model.getShooterHeightInches(),
                model.getTargetHiveHeightInches(),
                model.getLaunchAngleDegrees()
        );
        return velocityToRPM(launchSpeed);
    }

    /** Calculates calibrated target flywheel RPM from robot and target poses. */
    public static double getTargetRPM(KinematicsModel model) {
        return applyCalibration(getUncalibratedTargetRPM(model));
    }

    /**
     * Converts ball linear velocity (in/s) to flywheel RPM.
     * vBall = wheel surface speed * SLIP_FACTOR.
     */
    public static double velocityToRPM(double vBallInchesPerSec) {
        if (!Double.isFinite(vBallInchesPerSec)
                || vBallInchesPerSec <= 0.0
                || !Double.isFinite(SLIP_FACTOR)
                || SLIP_FACTOR <= 0.0) {
            return 0.0;
        }

        double circumferenceInches = 2.0 * Math.PI * WHEEL_RADIUS_INCHES;
        double wheelSurfaceSpeedNeeded = vBallInchesPerSec / SLIP_FACTOR;
        return (wheelSurfaceSpeedNeeded * 60.0) / circumferenceInches;
    }

    /** Applies the tunable model correction after physics converts ball speed to wheel RPM. */
    private static double applyCalibration(double calculatedRPM) {
        if (!Double.isFinite(RPM_CALIBRATION_MULTIPLIER)
                || RPM_CALIBRATION_MULTIPLIER <= 0.0) {
            return 0.0;
        }
        return calculatedRPM * RPM_CALIBRATION_MULTIPLIER;
    }

    /** Distance in inches to target wheel RPM using the default launcher geometry. */
    public static double getTargetRPM(double distanceInches) {
        return applyCalibration(velocityToRPM(calculateExitVelocity(distanceInches)));
    }

    /** Target wheel RPM using a measured distance and shooter/target heights. */
    public static double getTargetRPM(
            double distanceInches,
            double shooterHeightInches,
            double targetHeightInches
    ) {
        return applyCalibration(velocityToRPM(calculateExitVelocity(
                distanceInches,
                shooterHeightInches,
                targetHeightInches
        )));
    }

    /** Target wheel RPM from measured geometry, including a launch angle override. */
    public static double getTargetRPM(
            double distanceInches,
            double shooterHeightInches,
            double targetHeightInches,
            double launchAngleDegrees
    ) {
        return applyCalibration(velocityToRPM(calculateExitVelocity(
                distanceInches,
                shooterHeightInches,
                targetHeightInches,
                launchAngleDegrees
        )));
    }
}
