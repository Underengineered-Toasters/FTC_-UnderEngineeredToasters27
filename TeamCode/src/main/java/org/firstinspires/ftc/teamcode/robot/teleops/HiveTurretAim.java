package org.firstinspires.ftc.teamcode.robot.teleops;

import com.acmerobotics.dashboard.config.Config;

/**
 * Pure math: turret angle and power that point the shooter at a hive cell from odometry alone.
 * Field frame is Pedro's: (0,0) is the audience-side corner on the red side, +X runs toward the
 * blue wall, +Y runs away from the audience, heading 0 faces +X and grows counterclockwise.
 * The values below are live-tunable in FTC Dashboard; copy tuned values back here.
 */
@Config
public final class HiveTurretAim {
    /**
     * Turret pivot field position when odometry reads (0,0): the 16 in long, 13.5 in wide robot
     * flush in the corner, facing +X. The pivot sits above the IMU, 12 in behind the front (4 in
     * ahead of the back) and centered side to side. Pinpoint's pod offsets must be measured from
     * that same point, so odometry X/Y is the pivot itself.
     */
    public static double START_PIVOT_X = 4.0;
    /**
     *
     */
    public static double START_PIVOT_Y = 6.75;

    /**
     * TeleOp starts, as odometry values (pivot minus START_PIVOT).
     * Blue: bottom-left corner.
     * Red: top-right corner.
     */
    public static double BLUE_START_X = 2.75;
    public static double BLUE_START_Y = 2.75;
    public static double BLUE_START_HEADING_DEG = 0.0;
    public static double RED_START_X = 133.25;
    public static double RED_START_Y = 133.25;
    public static double RED_START_HEADING_DEG = -90.0;

    public static double BLUE_HIVE_X = 59.25;
    public static double RED_HIVE_X = 84.25;
    public static double AUDIENCE_CELL_Y = 53.42;
    public static double SCORING_CELL_Y = 90.57;
    /** Deadband (inches) around AUDIENCE_CELL_Y to prevent rapid target flipping. */
    public static double CELL_SWITCH_HYSTERESIS_IN = 2.5;

    /**
     * East Loop Components encoder ticks for one full turret turn, measured on the robot.
     */
    public static double TICKS_PER_TURRET_REV = 7415.0;
    /** +1: positive motor power turns the turret left (counterclockwise), -1: right. */
    public static double TURRET_DIRECTION = 1.0;
    /** Where the turret points at encoder zero, relative to robot forward (CCW degrees). */
    public static double TURRET_ZERO_OFFSET_DEG = 0.0;
    /** Never aim further than this from encoder zero, to protect the cables. */
    public static double TURRET_LIMIT_DEG = 170.0;

    public static double KP = 0.018;
    public static double MIN_POWER = 0.10;
    public static double MAX_POWER = 0.30;
    public static double TOLERANCE_DEG = 2.5;

    private HiveTurretAim() { }

    /** Odometry {x, y, heading radians} where this alliance's TeleOp starts. */
    public static double[] startPose(boolean blue) {
        return blue ? new double[] {BLUE_START_X, BLUE_START_Y, Math.toRadians(BLUE_START_HEADING_DEG)}
                : new double[] {RED_START_X, RED_START_Y, Math.toRadians(RED_START_HEADING_DEG)};
    }

    public static boolean targetsAudienceCell(double odometryY) {
        // The audience cell until the turret has driven past it, then the scoring cell.
        return odometryY + START_PIVOT_Y < AUDIENCE_CELL_Y;
    }

    /**
     * Hysteresis version: prevents flickering between audience and scoring cells
     * when the robot drives or sits near AUDIENCE_CELL_Y.
     */
    public static boolean targetsAudienceCell(double odometryY, boolean currentlyAudience) {
        double pivotY = odometryY + START_PIVOT_Y;
        if (currentlyAudience) {
            return pivotY < AUDIENCE_CELL_Y + CELL_SWITCH_HYSTERESIS_IN;
        }
        return pivotY < AUDIENCE_CELL_Y - CELL_SWITCH_HYSTERESIS_IN;
    }

    /** Field {x, y} of the turret pivot for an odometry pose. */
    public static double[] pivot(double odometryX, double odometryY) {
        return new double[] {odometryX + START_PIVOT_X, odometryY + START_PIVOT_Y};
    }

    /** Direction from the pivot to the hive relative to robot forward, CCW degrees. */
    public static double robotRelativeDeg(double[] pivot, double hiveX, double hiveY,
                                          double headingRad) {
        return wrapDeg(Math.toDegrees(Math.atan2(hiveY - pivot[1], hiveX - pivot[0]) - headingRad));
    }

    /** Turret angle from encoder zero (CCW degrees), limited so the turret cannot over-wind. */
    public static double turretTargetDeg(double robotRelativeDeg) {
        double target = wrapDeg(robotRelativeDeg - TURRET_ZERO_OFFSET_DEG);
        return Math.max(-TURRET_LIMIT_DEG, Math.min(TURRET_LIMIT_DEG, target));
    }

    /** Turret angle from encoder zero (CCW degrees). */
    public static double turretAngleDeg(int ticks) {
        return TURRET_DIRECTION * ticks * 360.0 / TICKS_PER_TURRET_REV;
    }

    /** Motor power toward the target. The error is not wrapped, so it never crosses the limit. */
    public static double power(double targetDeg, double currentDeg) {
        double error = targetDeg - currentDeg;
        if (!Double.isFinite(error) || Math.abs(error) <= TOLERANCE_DEG) return 0.0;
        double size = Math.min(MAX_POWER, Math.max(MIN_POWER, Math.abs(error) * KP));
        return TURRET_DIRECTION * Math.copySign(size, error);
    }

    public static double wrapDeg(double degrees) {
        return ((degrees + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }
}