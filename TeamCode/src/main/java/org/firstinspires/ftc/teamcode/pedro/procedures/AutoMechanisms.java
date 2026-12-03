package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.robot.subsystems.DualShooterSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.turret;
import org.firstinspires.ftc.teamcode.robot.teleops.AprilTagTargets;
import org.firstinspires.ftc.teamcode.robot.teleops.AprilTagVision;
import org.firstinspires.ftc.teamcode.robot.teleops.HiveTipDetector;
import org.firstinspires.ftc.vision.VisionPortal;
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
    // --- Shot sequencing (tunable live in FTC Dashboard) ---
    /** Shooter must be within this many RPM of target before feeding. */
    public static double READY_TOLERANCE_RPM = 80.0;
    /** Longest wait for spin-up, turret aim and HIVE check before deciding anyway. */
    public static double READY_TIMEOUT_SECONDS = 3.0;
    /** Intake + transfer run time per shooting spot. */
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
    public static boolean TRACK_WHILE_DRIVING = true;

    private static final String INTAKE_NAME = "intake";
    private static final String TURRET_NAME = "turret";
    private static final String CAMERA_NAME = "AprilTag Cam";

    private final AutoAim.Alliance alliance;
    private final DualShooterSubsystem shooter;
    private final Intake intake;          // null until "intake" is configured
    private final turret turretMotor;     // null until "turret" is configured
    private final AprilTagVision vision;  // null until the webcam is configured
    private final HiveTipDetector tipDetector = new HiveTipDetector();

    private boolean shooting;
    private boolean feeding;
    private boolean intaking;
    private double targetRpm;
    private double turretTargetDeg;
    private HiveTipDetector.State hiveState = HiveTipDetector.State.UNKNOWN;
    private double hiveTiltDeg;
    private String lastShot = "None";

    public AutoMechanisms(HardwareMap hardwareMap, AutoAim.Alliance alliance) {
        this.alliance = alliance;
        shooter = DualShooterSubsystem.tryCreateServoShooter(hardwareMap);
        if (shooter != null) shooter.stop();

        if (hardwareMap.tryGet(DcMotor.class, INTAKE_NAME) != null) {
            intake = new Intake();
            intake.init(hardwareMap);
        } else {
            intake = null;
        }

        if (hardwareMap.tryGet(DcMotor.class, TURRET_NAME) != null) {
            turretMotor = new turret();
            // Resets the turret encoder: the turret must be at its zero position at init.
            turretMotor.init(hardwareMap);
        } else {
            turretMotor = null;
        }

        if (hardwareMap.tryGet(WebcamName.class, CAMERA_NAME) != null) {
            vision = new AprilTagVision();
            vision.init(hardwareMap);
        } else {
            vision = null;
        }
    }

    /** Init-safe: reads the camera only, commands no motors. */
    public void updateVision() {
        if (vision == null) return;  // No camera: HIVE state stays UNKNOWN.
        VisionPortal.CameraState camera = vision.getCameraState();
        List<AprilTagDetection> fresh = vision.getFreshDetections();
        AprilTagDetection tag = fresh == null ? null : findAllianceHiveTag(fresh);
        HiveTipDetector.Sample sample = tag == null ? null : new HiveTipDetector.Sample(
                tag.ftcPose.pitch, tag.ftcPose.roll, tag.ftcPose.yaw, tag.frameAcquisitionNanoTime);
        HiveTipDetector.Output hive = tipDetector.update(System.nanoTime(),
                camera == VisionPortal.CameraState.STREAMING,
                camera == VisionPortal.CameraState.ERROR,
                fresh != null, sample);
        hiveState = hive.state;
        hiveTiltDeg = hive.tiltDeg;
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

        if (shooter != null) {
            targetRpm = shooting
                    ? DualShooterSubsystem.interpolateTargetRpm(
                            AutoAim.distanceToHive(pose.x(), pose.y(), pose.heading()))
                    : 0.0;
            shooter.setTargetRPM(targetRpm);
            shooter.update();
        }

        if (intake != null) {
            intake.setPower(feeding || intaking ? Intake.INTAKE_IN : Intake.INTAKE_STOP);
            intake.setTransferRunning(feeding);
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
        return hiveState == HiveTipDetector.State.TIPPED
                || (shooterReady() && turretAimed() && hiveState == HiveTipDetector.State.UPRIGHT);
    }

    /** Called after shotDecided() or the timeout; decides whether to actually feed. */
    public boolean shouldFeed() {
        if (!canShoot()) {
            lastShot = shooter == null
                    ? "Skipped: no shooter configured yet"
                    : "Skipped: intake missing";
            return false;
        }
        if (hiveState == HiveTipDetector.State.TIPPED) {
            lastShot = "Skipped: HIVE tipped";
            return false;
        }
        if (hiveState == HiveTipDetector.State.UNKNOWN && !FEED_IF_HIVE_UNKNOWN) {
            lastShot = "Skipped: HIVE not seen";
            return false;
        }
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
        if (shooter != null) shooter.stop();
        if (intake != null) {
            intake.setTransferRunning(false);
            intake.stopIntake();
        }
        if (turretMotor != null) turretMotor.stopTurret();
        if (vision != null) vision.close();
    }

    // --- State ---

    /**
     * Shooting needs the "shooter" CRServo and the intake. Until the shooter is added to the
     * robot configuration, every shot is skipped immediately and the routine just drives.
     * Adding the device enables shooting with no code change.
     */
    public boolean canShoot() {
        return shooter != null && intake != null;
    }

    public boolean shooterReady() {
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

    private AprilTagDetection findAllianceHiveTag(List<AprilTagDetection> detections) {
        for (AprilTagDetection detection : detections) {
            if (detection.ftcPose == null) continue;
            for (int id : alliance.hiveTagIds) {
                if (AprilTagTargets.matchesId(detection, id)) return detection;
            }
        }
        return null;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Shooter", shooter == null ? "NOT INSTALLED (shots skipped)" : String.format(
                "target %.0f / measured %.0f RPM%s", targetRpm, shooter.getPrimaryRPM(),
                shooterReady() ? " READY" : ""));
        telemetry.addData("Intake", intake == null ? "NOT INSTALLED"
                : feeding ? "FEEDING" : intaking ? "INTAKING" : "off");
        if (turretMotor == null) {
            telemetry.addData("Turret", "NOT INSTALLED (would aim %.1f deg)", turretTargetDeg);
        } else {
            telemetry.addData("Turret", "target %.1f / at %.1f deg%s", turretTargetDeg, turretDeg(),
                    turretAimed() ? " AIMED" : "");
        }
        telemetry.addData("Camera", vision == null ? "NOT INSTALLED" : vision.getCameraState());
        telemetry.addData("HIVE", vision == null ? "UNKNOWN (no camera)"
                : String.format("%s (tilt %.1f deg)", hiveState, hiveTiltDeg));
        telemetry.addData("Last shot", lastShot);
    }
}
