package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.robot.subsystems.EncoderDualShooterSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.robot.teleops.AprilTagVision;
import org.firstinspires.ftc.teamcode.robot.teleops.HiveTipDetector;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

/**
 * Shooter, intake/transfer, turret and HIVE AprilTag check for the Pedro autonomous routines.
 * {@link #update(Pose)} must run every loop; commands only flip the requested state.
 * Every mechanism is a placeholder until its device is in the robot configuration: a missing
 * shooter, intake, turret or camera is reported as NOT INSTALLED and skipped, so the routine
 * still drives on odometry alone. Adding a device enables it with no code change.
 */
@Config
public final class AutoMechanisms {
    /** Keep collecting for this long after each intake path ends. Set before START. */
    public static double INTAKE_AFTER_PATH_SECONDS = 1.0;

    // --- Shot sequencing (tunable live in FTC Dashboard) ---
    /** Shooter must be within this many RPM of target before feeding. */
    public static double READY_TOLERANCE_RPM = 80.0;
    /** Longest wait for spin-up, turret aim and HIVE check before deciding anyway. */
    public static double READY_TIMEOUT_SECONDS = 3.0;
    /** Shared intake motor run time per shooting spot. */
    public static double FEED_SECONDS = 1.5;
    /** Feed after the timeout even if the shooter or turret never settled. */
    public static boolean FEED_IF_NOT_READY = true;
    /** Feed when the camera never confirmed the HIVE state. A confirmed TIPPED HIVE never feeds. */
    public static boolean FEED_IF_HIVE_UNKNOWN = true;

    // --- Turret (ASSUMED values: calibrate on the robot) ---
    /** Encoder ticks per turret degree: 537.7 CPR motor x 110:20 gearing / 360. */
    public static double TURRET_TICKS_PER_DEG = 537.7 * (110.0 / 20.0) / 360.0;
    /** +1 if positive turret power turns counter-clockwise (seen from above), else -1. */
    public static double TURRET_DIRECTION = -1.0;
    /** Shooter direction at turret zero relative to robot heading; 180 = toward the robot back. */
    public static double TURRET_ZERO_OFFSET_DEG = 180.0;
    /** Turret will not be commanded past +/- this angle from zero. */
    public static double TURRET_LIMIT_DEG = 170.0;
    public static double TURRET_KP = 0.02;
    public static double TURRET_MAX_POWER = 0.40;
    public static double TURRET_AIM_TOLERANCE_DEG = 2.0;
    /** Keep the turret pointed at the nearest HIVE while driving, not just while shooting. */
    public static boolean TRACK_WHILE_DRIVING = false;

    private static final String INTAKE_NAME = "intake";
    private static final String TURRET_NAME = "turret";

    private final HiveTracker hive;
    private final EncoderDualShooterSubsystem dualShooter; // motors "shooter1" and "shooter2"
    private final ShooterSubsystem shooter;               // fallback single servo shooter
    private final Intake intake;          // null until "intake" is configured
    private final Turret turretMotor;     // null until "turret" is configured
    private final AprilTagVision vision;  // null until the webcam is configured

    private boolean shooting;
    private boolean feeding;
    private boolean intaking;
    private double targetRpm;
    private double turretTargetDeg;
    private String lastShot = "None";

    public AutoMechanisms(HardwareMap hardwareMap, AutoAim.Alliance alliance) {
        hive = new HiveTracker(alliance);
        dualShooter = EncoderDualShooterSubsystem.tryCreate(hardwareMap, false);
        if (dualShooter != null) {
            dualShooter.stop();
            shooter = null;
        } else {
            shooter = ShooterSubsystem.tryCreateServoShooter(hardwareMap);
            if (shooter != null) shooter.stop();
        }

        if (hardwareMap.tryGet(DcMotor.class, INTAKE_NAME) != null) {
            intake = new Intake();
            intake.init(hardwareMap);
        } else {
            intake = null;
        }

        if (hardwareMap.tryGet(DcMotor.class, TURRET_NAME) != null) {
            turretMotor = new Turret();
            // Resets the turret encoder: the turret must be at its zero position at init.
            turretMotor.init(hardwareMap);
        } else {
            turretMotor = null;
        }

        if (hardwareMap.tryGet(WebcamName.class, AprilTagVision.CAMERA_NAME) != null) {
            vision = new AprilTagVision();
            vision.init(hardwareMap);
        } else {
            vision = null;
        }
    }

    /** Init-safe: reads the camera only, commands no motors. */
    public void updateVision() {
        if (vision == null) return;  // No camera: HIVE state stays UNKNOWN.
        List<AprilTagDetection> fresh = vision.getFreshDetections();
        hive.update(System.nanoTime(), vision.getCameraState(), fresh);
    }

    /** Runs one control step for every mechanism. Call once per loop after follower.update(). */
    public void update(Pose pose) {
        updateVision();

        turretTargetDeg = AutoAim.turretTargetDeg(pose.x(), pose.y(), pose.heading(),
                TURRET_ZERO_OFFSET_DEG, TURRET_LIMIT_DEG);

        if (turretMotor == null) {
            // No turret: nothing to aim; shots rely on the robot's path heading.
        } else if ((shooting || TRACK_WHILE_DRIVING) && !turretAimed()) {
            double error = turretTargetDeg - turretDeg();
            turretMotor.setPower(TURRET_DIRECTION
                    * Range.clip(TURRET_KP * error, -TURRET_MAX_POWER, TURRET_MAX_POWER));
        } else {
            turretMotor.stopTurret();
        }

        targetRpm = shooting
                ? ShooterSubsystem.interpolateTargetRpm(
                        AutoAim.distanceToHive(pose.x(), pose.y(), pose.heading()))
                : 0.0;
        if (dualShooter != null) {
            dualShooter.setTargetRPM(targetRpm);
            dualShooter.update();
        } else if (shooter != null) {
            shooter.setTargetRPM(targetRpm);
            shooter.update();
        }

        if (intake != null) {
            intake.setRunning(feeding || intaking);
        }
    }

    // --- Requests used by the autonomous commands ---

    public void startShot() {
        shooting = true;
        intaking = false;
        lastShot = "Spinning up";
    }

    /** True once feeding can begin, or once a confirmed TIPPED HIVE makes the shot pointless. */
    public boolean shotDecided() {
        // Placeholder until the shooter is installed: skip the shot at once instead of
        // waiting out READY_TIMEOUT_SECONDS at every shooting spot.
        if (!canShoot()) return true;
        return hive.state() == HiveTipDetector.State.TIPPED
                || (shooterReady() && turretAimed() && hive.state() == HiveTipDetector.State.UPRIGHT);
    }

    /** Timed shots feed from the start, including spin-up. */
    void startTimedShot() {
        if (!canFeedTarget()) return;
        startShot();
        feeding = true;
        lastShot = "Feeding (timed)";
    }

    /** Hardware and HIVE checks shared by timed and readiness-based shots. */
    boolean canFeedTarget() {
        if (!canShoot()) {
            lastShot = (shooter == null && dualShooter == null)
                    ? "Skipped: no shooter configured yet"
                    : "Skipped: intake missing";
            return false;
        }
        if (hive.state() == HiveTipDetector.State.TIPPED) {
            lastShot = "Skipped: HIVE tipped";
            return false;
        }
        if (hive.state() == HiveTipDetector.State.UNKNOWN && !FEED_IF_HIVE_UNKNOWN) {
            lastShot = "Skipped: HIVE not seen";
            return false;
        }
        return true;
    }

    /** Called after shotDecided() or the timeout; decides whether to actually feed. */
    public boolean shouldFeed() {
        if (!canFeedTarget()) return false;
        boolean settled = shooterReady() && turretAimed();
        if (!settled && !FEED_IF_NOT_READY) {
            lastShot = "Skipped: not ready at timeout";
            return false;
        }
        lastShot = settled ? "Feeding" : "Feeding after timeout";
        return true;
    }

    public void setFeeding(boolean on) { feeding = on; }

    public void endShot() {
        shooting = false;
        feeding = false;
        if (lastShot.startsWith("Feeding")) lastShot = "Fired";
    }

    public void setIntaking(boolean on) { intaking = on; }

    public void stop() {
        shooting = false;
        feeding = false;
        intaking = false;
        if (dualShooter != null) dualShooter.stop();
        if (shooter != null) shooter.stop();
        if (intake != null) {
            intake.stopIntake();
        }
        if (turretMotor != null) turretMotor.stopTurret();
        if (vision != null) vision.close();
    }

    // --- State ---

    boolean isShooting() { return shooting; }
    boolean isFeeding() { return feeding; }
    boolean isIntaking() { return intaking && intake != null; }

    /** Missing hardware disables firing. Timed shots still keep their full stationary interval. */
    public boolean canShoot() {
        return (dualShooter != null || shooter != null) && intake != null;
    }

    public boolean shooterReady() {
        if (dualShooter != null) {
            return dualShooter.isReadyToShoot(READY_TOLERANCE_RPM);
        }
        if (shooter == null || targetRpm <= 0.0) return false;
        double measured = shooter.getPrimaryRPM();
        return Double.isFinite(measured) && Math.abs(measured - targetRpm) <= READY_TOLERANCE_RPM;
    }

    /** Always true without a turret so a missing turret never blocks a shot. */
    public boolean turretAimed() {
        if (turretMotor == null) return true;
        return Math.abs(turretTargetDeg - turretDeg()) <= TURRET_AIM_TOLERANCE_DEG;
    }

    private double turretDeg() {
        return TURRET_DIRECTION * turretMotor.getCurrentPosition() / TURRET_TICKS_PER_DEG;
    }

    public void addTelemetry(Telemetry telemetry) {
        if (dualShooter != null) {
            telemetry.addData("Shooter (shooter1 & shooter2)", "target %.0f / measured %.0f RPM%s",
                    targetRpm, dualShooter.getCurrentWheelRPM(), shooterReady() ? " READY" : "");
        } else {
            telemetry.addData("Shooter", shooter == null ? "NOT INSTALLED (timed stops still apply)" : String.format(
                    "target %.0f / measured %.0f RPM%s", targetRpm, shooter.getPrimaryRPM(),
                    shooterReady() ? " READY" : ""));
        }
        telemetry.addData("Intake", intake == null ? "NOT INSTALLED"
                : feeding ? "FEEDING" : intaking ? "INTAKING" : "off");
        if (turretMotor == null) {
            telemetry.addData("Turret", "NOT INSTALLED (would aim %.1f deg)", turretTargetDeg);
        } else {
            telemetry.addData("Turret", "target %.1f / at %.1f deg%s", turretTargetDeg, turretDeg(),
                    turretAimed() ? " AIMED" : "");
        }
        telemetry.addData("Camera", vision == null ? AprilTagVision.CAMERA_NAME + " / Not configured"
                : vision.getCameraStatus());
        telemetry.addData("HIVE", vision == null ? "UNKNOWN (no camera)" : hive.status());
        telemetry.addData("Last shot", lastShot);
    }
}
