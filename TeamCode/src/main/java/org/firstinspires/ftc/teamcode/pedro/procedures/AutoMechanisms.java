package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.pedro.Constants;
// import org.firstinspires.ftc.teamcode.pedro.PollenVision;
// import org.firstinspires.ftc.vision.opencv.Circle;
import org.firstinspires.ftc.teamcode.robot.subsystems.EncoderDualShooterSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Robot;
import org.firstinspires.ftc.teamcode.robot.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.robot.teleops.AprilTagTargets;
import org.firstinspires.ftc.teamcode.robot.teleops.AprilTagVision;
import org.firstinspires.ftc.teamcode.robot.teleops.HiveTipDetector;
import org.firstinspires.ftc.teamcode.robot.teleops.HiveTurretAim;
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
    private static final String FLOWER_RAMP_NAME = "flowerRamp";

    private final HiveTracker hive;
    private final EncoderDualShooterSubsystem dualShooter; // motors "shooter1" and "shooter2"
    private final ShooterSubsystem shooter;               // fallback single servo shooter
    private final Intake intake;          // null until "intake" is configured
    private final Turret turretMotor;     // null until "turret" is configured
    private final Servo flowerRamp;       // null until "flowerRamp" is configured
    private final AprilTagVision vision;  // null until the webcam is configured

    // private PollenVision pollen;
    // private String pollenStatus = "Not configured";
    // private Circle pollenTarget;
    // private long lastPollenRead;
    private boolean waitingForBlueAudience;
    private long blueWaitStartNanos;

    private boolean shooting;
    private boolean feeding;
    private boolean intaking;
    private boolean flowerRampDeployed;
    private double targetRpm;
    private double turretTargetDeg;
    private Double fixedTurretDeg;
    private String lastShot = "None";

    public AutoMechanisms(HardwareMap hardwareMap, AutoAim.Alliance alliance) {
        hive = new HiveTracker(alliance);
        dualShooter = Constants.ENABLE_SHOOTER
                ? EncoderDualShooterSubsystem.tryCreate(hardwareMap, false) : null;
        if (dualShooter != null) {
            dualShooter.stop();
            shooter = null;
        } else {
            shooter = Constants.ENABLE_SHOOTER
                    ? ShooterSubsystem.tryCreateServoShooter(hardwareMap) : null;
            if (shooter != null) shooter.stop();
        }

        if (Constants.ENABLE_INTAKE
                && hardwareMap.tryGet(DcMotor.class, INTAKE_NAME) != null) {
            intake = new Intake();
            intake.init(hardwareMap);
        } else {
            intake = null;
        }

        if (Constants.ENABLE_TURRET
                && hardwareMap.tryGet(DcMotor.class, TURRET_NAME) != null) {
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

        flowerRamp = hardwareMap.tryGet(Servo.class, FLOWER_RAMP_NAME);
        setFlowerRampDeployed(false);

        // try {
        //     WebcamName camera = hardwareMap.tryGet(WebcamName.class, PollenVision.CAMERA_NAME);
        //     if (camera != null) {
        //         // Leave the Driver Station preview to the AprilTag portal.
        //         if (camera.isAttached()) pollen = new PollenVision(camera, false);
        //         else pollenStatus = "Disconnected";
        //     }
        // } catch (RuntimeException e) {
        //     pollenStatus = "Open failed: " + e.getClass().getSimpleName();
        // }
    }

    /** Init-safe: reads the camera only, commands no motors. */
    public void updateVision() {
        long now = System.nanoTime();
        if (vision != null) {
            List<AprilTagDetection> fresh = vision.getFreshDetections();
            hive.update(now, vision.getCameraState(), fresh);
            if (waitingForBlueAudience && sawBlueAudienceSince(fresh, blueWaitStartNanos)) {
                waitingForBlueAudience = false;
            }
        }
        // Sample at 10 Hz for telemetry without taking drive control from Pedro.
        // if (pollen != null && (lastPollenRead == 0 || now - lastPollenRead >= 100_000_000L)) {
            // lastPollenRead = now;
            // pollenTarget = pollen.largestPollen();
        // }
    }

    /** Runs one control step for every mechanism. Call once per loop after follower.update(). */
    public void update(Pose pose) {
        update(pose, TURRET_ZERO_OFFSET_DEG);
    }

    public void update(Pose pose, double turretZeroOffsetDeg) {
        updateVision();

        // Encoder zero is the physical starting direction, including the route's offset.
        turretTargetDeg = fixedTurretDeg != null ? fixedTurretDeg
                : AutoAim.turretTargetDeg(pose.x(), pose.y(), pose.heading(),
                turretZeroOffsetDeg, TURRET_LIMIT_DEG);

        if (turretMotor == null) {
            // No turret: nothing to aim; shots rely on the robot's path heading.
        } else if ((fixedTurretDeg != null || shooting || TRACK_WHILE_DRIVING) && !turretAimed()) {
            double error = turretTargetDeg - turretDeg();
            turretMotor.setPower(HiveTurretAim.TURRET_DIRECTION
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

    void beginBlueAudienceWait() {
        blueWaitStartNanos = System.nanoTime();
        waitingForBlueAudience = true;
    }

    boolean waitingForBlueAudience() {
        return waitingForBlueAudience;
    }

    static boolean sawBlueAudienceSince(List<AprilTagDetection> fresh, long startNanos) {
        if (fresh == null) return false;
        for (AprilTagDetection detection : fresh) {
            if (detection.frameAcquisitionNanoTime >= startNanos
                    && AprilTagVision.BLUE_AUDIENCE.equals(AprilTagTargets.nameOf(detection))) {
                return true;
            }
        }
        return false;
    }

    // --- Requests used by the autonomous commands ---

    /** Preset angles are CCW degrees from the encoder reset at INIT. */
    void holdTurretDeg(double degrees) {
        fixedTurretDeg = Range.clip(degrees, -TURRET_LIMIT_DEG, TURRET_LIMIT_DEG);
    }

    void resumeTurretTracking() {
        fixedTurretDeg = null;
    }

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
            if (!Constants.ENABLE_SHOOTER || !Constants.ENABLE_INTAKE) {
                lastShot = "Skipped: shooter or intake disabled";
                return false;
            }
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

    /** Deploys or retracts the flower ramp servo using Robot's calibrated positions. */
    public void setFlowerRampDeployed(boolean deployed) {
        flowerRampDeployed = deployed;
        if (flowerRamp != null) {
            flowerRamp.setPosition(deployed ? Robot.FLOWER_RAMP_DEPLOYED : Robot.FLOWER_RAMP_RETRACTED);
        }
    }

    public boolean isFlowerRampDeployed() {
        return flowerRampDeployed;
    }

    public void stop() {
        shooting = false;
        feeding = false;
        intaking = false;
        setFlowerRampDeployed(false);
        if (dualShooter != null) dualShooter.stop();
        if (shooter != null) shooter.stop();
        if (intake != null) {
            intake.stopIntake();
        }
        if (turretMotor != null) turretMotor.stopTurret();
        if (vision != null) vision.close();
        // if (pollen != null) pollen.close();
    }

    // --- State ---

    double turretTargetDeg() { return turretTargetDeg; }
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
        return HiveTurretAim.turretAngleDeg(turretMotor.getCurrentPosition());
    }

    public void addTelemetry(Telemetry telemetry) {
        if (dualShooter != null) {
            telemetry.addData("Shooter (shooter1 & shooter2)", "target %.0f / measured %.0f RPM%s",
                    targetRpm, dualShooter.getCurrentWheelRPM(), shooterReady() ? " READY" : "");
        } else if (!Constants.ENABLE_SHOOTER) {
            telemetry.addData("Shooter", "DISABLED");
        } else {
            telemetry.addData("Shooter", shooter == null ? "NOT INSTALLED (timed stops still apply)" : String.format(
                    "target %.0f / measured %.0f RPM%s", targetRpm, shooter.getPrimaryRPM(),
                    shooterReady() ? " READY" : ""));
        }
        telemetry.addData("Intake", !Constants.ENABLE_INTAKE ? "DISABLED"
                : intake == null ? "NOT INSTALLED"
                : feeding ? "FEEDING" : intaking ? "INTAKING" : "off");
        if (!Constants.ENABLE_TURRET) {
            telemetry.addData("Turret", "DISABLED");
        } else if (turretMotor == null) {
            telemetry.addData("Turret", "NOT INSTALLED (would aim %.1f deg)", turretTargetDeg);
        } else if (turretMotor.getFault() != null) {
            telemetry.addData("Turret", "STOPPED: %s", turretMotor.getFault());
        } else {
            telemetry.addData("Turret", "target %.1f / at %.1f deg%s", turretTargetDeg, turretDeg(),
                    turretAimed() ? " AIMED" : "");
        }
        telemetry.addData("AprilTag camera", vision == null ? AprilTagVision.CAMERA_NAME + " / Not configured"
                : vision.getCameraStatus());
        telemetry.addData("HIVE", vision == null ? "UNKNOWN (no camera)" : hive.status());
        // telemetry.addData("Pollen camera", "%s / %s", PollenVision.CAMERA_NAME,
                // pollen == null ? pollenStatus : pollen.portal().getCameraState());
        // if (pollenTarget != null) {
            // telemetry.addData("Pollen (px)", "center %.0f, %.0f / radius %.1f",
                    // pollenTarget.getX(), pollenTarget.getY(), pollenTarget.getRadius());
        // } else {
            // telemetry.addData("Pollen", "No detection");
        // }
        if (waitingForBlueAudience) telemetry.addLine("Waiting for Blue Audience AprilTag (38-41)");
        telemetry.addData("flowerRamp", flowerRamp == null
                ? "NOT INSTALLED"
                : String.format("%s (%.3f)", flowerRampDeployed ? "DEPLOYED" : "RETRACTED",
                        flowerRamp.getPosition()));
        telemetry.addData("Last shot", lastShot);
    }
}
