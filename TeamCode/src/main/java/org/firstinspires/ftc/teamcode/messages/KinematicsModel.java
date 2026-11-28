package org.firstinspires.ftc.teamcode.messages;

import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.robot.DualShooterKinematics;

/** Shot geometry inputs used by the shooter RPM calculator. */
public final class KinematicsModel {
    private final Vector2d botPose;
    private final Vector2d hivePose;
    private final double targetHiveHeightInches;
    private final double shooterHeightInches;
    private final double launchAngleDegrees;
    private final double shooterOffsetTowardHiveInches;

    public KinematicsModel(Vector2d botPose, Vector2d hivePose) {
        this(
                botPose,
                hivePose,
                DualShooterKinematics.TARGET_HIVE_HEIGHT_INCHES,
                DualShooterKinematics.SHOOTER_HEIGHT_INCHES,
                DualShooterKinematics.LAUNCH_ANGLE_DEG,
                0.0
        );
    }

    public KinematicsModel(
            Vector2d botPose,
            Vector2d hivePose,
            double targetHiveHeightInches,
            double shooterHeightInches,
            double launchAngleDegrees
    ) {
        this(botPose, hivePose, targetHiveHeightInches, shooterHeightInches,
                launchAngleDegrees, 0.0);
    }

    public KinematicsModel(
            Vector2d botPose,
            Vector2d hivePose,
            double targetHiveHeightInches,
            double shooterHeightInches,
            double launchAngleDegrees,
            double shooterOffsetTowardHiveInches
    ) {
        this.botPose = botPose;
        this.hivePose = hivePose;
        this.targetHiveHeightInches = targetHiveHeightInches;
        this.shooterHeightInches = shooterHeightInches;
        this.launchAngleDegrees = launchAngleDegrees;
        this.shooterOffsetTowardHiveInches = shooterOffsetTowardHiveInches;
    }

    public Vector2d getBotPose() {
        return botPose;
    }

    public Vector2d getHivePose() {
        return hivePose;
    }

    public double getTargetHiveHeightInches() {
        return targetHiveHeightInches;
    }

    public double getShooterHeightInches() {
        return shooterHeightInches;
    }

    public double getLaunchAngleDegrees() {
        return launchAngleDegrees;
    }

    public double getShooterOffsetTowardHiveInches() {
        return shooterOffsetTowardHiveInches;
    }

    public double getHorizontalDistanceInches() {
        return botPose.minus(hivePose).norm();
    }
}
