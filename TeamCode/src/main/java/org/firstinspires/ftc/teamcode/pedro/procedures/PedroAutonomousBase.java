package org.firstinspires.ftc.teamcode.pedro.procedures;

import android.util.Log;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/** Shared safe runner for the Pedro autonomous routines: paths plus shooting and intake. */
public abstract class PedroAutonomousBase extends LinearOpMode {
    private static final double DRIVE_SPEED_INCHES_PER_SECOND = 66.88;

    private boolean brakingForMechanism;
    protected Follower follower;
    protected GoBildaPinpointDriver pinpoint;
    protected AutoMechanisms mechanisms;

    protected abstract AutoAim.Alliance alliance();
    protected abstract Pose startPose();
    protected abstract Command autoRoutine();

    /** Shooter direction at encoder reset, measured counterclockwise from robot forward. */
    protected double turretZeroOffsetDeg() { return AutoMechanisms.TURRET_ZERO_OFFSET_DEG; }

    /** Override to arm a single routine that has been checked on the field. */
    protected boolean armed() { return Constants.AUTONOMOUS_ARMED; }

    protected boolean driveOnly() { return false; }

    /** Per-routine turret clearance from the mag switch, in encoder ticks. */
    protected int turretHomeBackoffTicks() { return 1189; }

    /** Called during INIT only for drive-only routines. */
    protected void onDriveOnlyInit() {
        telemetry.addLine("Drive-only test");
    }

    @Override
    public final void runOpMode() {
        if (!armed()) {
            telemetry.addLine("AUTO DISARMED: set Constants.AUTONOMOUS_ARMED to true after calibration.");
            telemetry.update();
            waitForStart();
            return;
        }

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        // Same device the Pedro localizer reads; used here only for diagnostics.
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        follower.setPose(startPose());
        follower.update();
        if (!driveOnly()) {
            mechanisms = new AutoMechanisms(hardwareMap, alliance());
        }
        if (!driveOnly() && !homeTurretDuringInit()) {
            telemetry.addLine("AUTO ABORTED: turret homing failed.");
            telemetry.update();
            follower.stop();
            if (mechanisms != null) mechanisms.stop();
            return;
        }
        String abortReason;
        try {
            abortReason = runArmed();
        } finally {
            // stop() clears the follower state. With no more updates, zero the motors explicitly.
            follower.stop();
            follower.drivetrain.stop();
            if (mechanisms != null) mechanisms.stop();
            Scheduler.reset();
        }

        // Keep the reason visible without ticking the scheduler or holding the endpoint.
        while (abortReason != null && opModeIsActive()) {
            telemetry.addLine(abortReason);
            addPinpointTelemetry();
            telemetry.update();
            idle();
        }
    }

    private boolean homeTurretDuringInit() {
        DcMotor turret = hardwareMap.tryGet(DcMotor.class, "turret");
        TouchSensor mag = hardwareMap.tryGet(TouchSensor.class, "mag");
        if (turret == null || mag == null) return true;
        turret.setPower(0.0);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        ElapsedTime timer = new ElapsedTime();
        boolean homed = mag.isPressed();
        if (!homed) {
            timer.reset();
            while (opModeInInit() && !isStopRequested() && !mag.isPressed()
                    && timer.seconds() < 5.0) {
                turret.setPower(-0.30);
                telemetry.addData("Turret homing", "seeking mag %.1f / 5.0 s", timer.seconds());
                telemetry.update();
                idle();
            }
            turret.setPower(0.0);
            homed = mag.isPressed();
        }
        if (!homed) return false;
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        int requestedBackoffTicks = turretHomeBackoffTicks();
        int backoffTicks = Math.max(-1189, Math.min(1189, requestedBackoffTicks));
        int backoffDirection = Integer.compare(backoffTicks, 0);
        int backoffTarget = Math.abs(backoffTicks);
        ElapsedTime backoffTimer = new ElapsedTime();
        backoffTimer.reset();
        while (opModeInInit() && !isStopRequested()
                && backoffDirection != 0
                && Math.abs(turret.getCurrentPosition()) < backoffTarget
                && backoffTimer.seconds() < 5.0) {
            turret.setPower(0.30 * backoffDirection);
            telemetry.addData("Turret backoff", "%d / %d ticks",
                    Math.abs(turret.getCurrentPosition()), backoffTarget);
            telemetry.update();
            idle();
        }
        turret.setPower(0.0);
        boolean backedOff = opModeInInit() && !isStopRequested()
                && backoffDirection != 0
                && Math.abs(turret.getCurrentPosition()) >= backoffTarget;
        if (backedOff) {
            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        return backedOff;
    }

    private DcMotorEx[] getDiagnosticMotors() {
        // Match Pedro's wheel power order: FL, FR, BL, BR.
        DcMotorEx[] motors = new DcMotorEx[Constants.DRIVE_MOTOR_NAMES.length];
        for (int i = 0; i < motors.length; i++) {
            motors[i] = hardwareMap.get(DcMotorEx.class, Constants.DRIVE_MOTOR_NAMES[i]);
        }
        return motors;
    }

    private String runArmed() {
        final DcMotorEx[] diagnosticMotors = driveOnly() ? getDiagnosticMotors() : null;

        // Init loop: confirm both pods are alive before pressing start. Rolling a pod by hand should
        // change its tick count. Only the Pinpoint is polled here so no drive motors are commanded.
        while (opModeInInit()) {
            pinpoint.update();
            telemetry.addLine("Place robot at the start pose, then press start.");
            telemetry.addData("Start pose", "(%.2f, %.2f, %.1f deg)",
                    startPose().x(), startPose().y(), Math.toDegrees(startPose().heading()));
            addPinpointTelemetry();
            if (mechanisms != null) {
                mechanisms.updateVision();
                mechanisms.addTelemetry(telemetry);
            } else {
                onDriveOnlyInit();
            }
            telemetry.update();
            idle();
        }
        if (isStopRequested()) return null;

        // Re-apply the start pose so any nudging during init is discarded.
        follower.setPose(startPose());
        follower.update();

        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            return "AUTO ABORTED: Pinpoint is not READY; robot will not move.";
        }

        PathStallDetector stallDetector = new PathStallDetector();
        Path lastPath = null;
        int pathNumber = 0;
        String previousAction = null;
        long actionStart = 0;
        Command routine = autoRoutine();
        schedule(routine);
        while (opModeIsActive()) {
            follower.update();
            // Capture the path that produced this update's wheel powers before Ivy starts the next one.
            Path path = follower.currentPath();
            if (path != null && path != lastPath) {
                // Pedro's pathIndex starts over for every separate follow command.
                lastPath = path;
                pathNumber++;
                previousAction = null;
            }
            long now = System.nanoTime();
            PathStallDetector.Status status = updatePathMotion(stallDetector, now);
            if (path != null && status == PathStallDetector.Status.STALLED) {
                return String.format(Locale.US,
                        "AUTO STOPPED - STALL on path %d after %.1f s without motion. "
                                + "%.3f in remaining, heading error %.2f deg.",
                        pathNumber, PathStallDetector.TIMEOUT_SECONDS, follower.distanceToEndpoint(),
                        PathStallDetector.headingErrorDegrees(follower.pose(), path.endPose()));
            }
            if (path != null && status == PathStallDetector.Status.SETTLED) {
                telemetry.addData("Path settled", "%d with %.3f in remaining", pathNumber,
                        follower.pose().distance(path.endPose()));
                path = null;
            }
            String action = brakingForMechanism ? "BRAKING FOR MECHANISM"
                    : actionLabel(follower.mode(), mechanisms, routine.done());
            if (!action.equals(previousAction)) {
                previousAction = action;
                actionStart = now;
            }
            telemetry.addData("Auto action", "%s  %.1f s", action, (now - actionStart) / 1e9);
            Velocity velocity = follower.velocity();
            telemetry.addData("Field speed (in/s)", "X %+.1f  Y %+.1f", velocity.vx, velocity.vy);
            if (brakingForMechanism) {
                telemetry.addData("Turn rate (deg/s)", "%.1f", Math.toDegrees(velocity.omega));
            }
            telemetry.addData("Follower mode", follower.mode());
            if (lastPath != null) {
                Pose target = lastPath.endPose();
                telemetry.addData(path == null ? "Last path" : "Active path",
                        "%d to (%.2f, %.2f)", pathNumber, target.x(), target.y());
            }
            if (path != null) {
                telemetry.addData("Distance remaining", "%.2f in", follower.distanceToEndpoint());
                telemetry.addData("Path progress", "%.1f%% (end at %.1f%%)",
                        100 * follower.parametricCompletion(),
                        100 * (1 - Constants.foresightConfig.parametricTConstraint.get()));
                telemetry.addData("At end", follower.atParametricEnd());
            }
            if (!follower.idle() && follower.drivetrain instanceof Mecanum) {
                double[] powers = ((Mecanum) follower.drivetrain).wheelPowers;
                telemetry.addData("Power FL FR BL BR", "%.3f %.3f %.3f %.3f",
                        powers[0], powers[1], powers[2], powers[3]);
                if (diagnosticMotors != null && follower.mode() == Follower.Mode.FOLLOW) {
                    Log.d("PedroDiagnostics", String.format(Locale.US,
                            "FL=%.3f FR=%.3f BL=%.3f BR=%.3f " +
                                    "X=%.2f Y=%.2f Heading=%.2f " +
                                    "VX=%.2f VY=%.2f Remaining=%.2f " +
                                    "FL_ticksPerSec=%.1f FR_ticksPerSec=%.1f " +
                                    "BL_ticksPerSec=%.1f BR_ticksPerSec=%.1f",
                            powers[0], powers[1], powers[2], powers[3],
                            follower.pose().x(), follower.pose().y(),
                            Math.toDegrees(follower.pose().heading()),
                            velocity.vx, velocity.vy,
                            follower.distanceToEndpoint(),
                            diagnosticMotors[0].getVelocity(), diagnosticMotors[1].getVelocity(),
                            diagnosticMotors[2].getVelocity(), diagnosticMotors[3].getVelocity()));
                }
            }
            Scheduler.execute();
            telemetry.addData("x", "%.2f", follower.pose().x());
            telemetry.addData("y", "%.2f", follower.pose().y());
            telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(follower.pose().heading()));
            // follower.update() already refreshed the Pinpoint, so these are current.
            addPinpointTelemetry();
            if (mechanisms != null) {
                mechanisms.update(follower.pose(), turretZeroOffsetDeg());
                mechanisms.addTelemetry(telemetry);
            }
            telemetry.update();
        }
        return null;
    }

    ElapsedTime newMechanismTimer() {
        return new ElapsedTime();
    }

    /** Cancel endpoint corrections and wait for the chassis to stop before timing a shot or intake. */
    private Command stopForMechanism() {
        return Command.build()
                .setStart(() -> {
                    brakingForMechanism = true;
                    follower.stop();
                    follower.drivetrain.stop(true);
                })
                .setDone(() -> {
                    Velocity v = follower.velocity();
                    // Allow for Pinpoint noise while checking both translation and rotation.
                    return Math.hypot(v.vx, v.vy) <= 0.5 && Math.abs(v.omega) <= Math.toRadians(3);
                })
                .setEnd(reason -> brakingForMechanism = false);
    }

    /** Keep the scheduler and both cameras running while stopped at the first Blue shot. */
    protected Command waitForBlueAudienceTag() {
        return sequential(stopForMechanism(), Command.build()
                .setStart(() -> mechanisms.beginBlueAudienceWait())
                .setDone(() -> !mechanisms.waitingForBlueAudience()));
    }

    /** Stay braked for the full duration, even when the shooter or feed is unavailable. */
    protected Command shoot(double seconds) {
        if (!Double.isFinite(seconds) || seconds <= 0.0) return instant(() -> { });
        ElapsedTime timer = newMechanismTimer();
        Command timedShot = Command.build()
                .setStart(() -> {
                    timer.reset();
                    mechanisms.startTimedShot();
                })
                .setExecute(() -> {
                    // A feed cutoff stops the mechanisms without releasing the drivetrain.
                    if (mechanisms.isShooting() && !mechanisms.canFeedTarget()) {
                        mechanisms.endShot();
                    }
                })
                .setDone(() -> timer.seconds() >= seconds)
                .setEnd(reason -> mechanisms.endShot());
        return sequential(stopForMechanism(), timedShot);
    }

    /**
     * Stops in place and shoots at the nearest HIVE: spins up to the distance-table RPM while
     * the turret aims, waits for speed + aim + an UPRIGHT HIVE (or the timeout), then runs
     * intake + transfer for a fixed time. A confirmed TIPPED HIVE skips the feed.
     */
    protected Command shoot() {
        return sequential(
                stopForMechanism(),
                instant(() -> mechanisms.startShot()),
                race(waitUntil(() -> mechanisms.shotDecided()),
                        waitMs(AutoMechanisms.READY_TIMEOUT_SECONDS * 1000.0)),
                conditional(() -> mechanisms.shouldFeed(),
                        sequential(
                                instant(() -> mechanisms.setFeeding(true)),
                                waitMs(AutoMechanisms.FEED_SECONDS * 1000.0)),
                        // Not Command.NOOP: ivy 1.1.1's NOOP has no start/done actions and
                        // throws a NullPointerException when Conditional starts it.
                        instant(() -> { })),
                instant(() -> mechanisms.endShot()));
    }

    // Run before Scheduler.execute() so Ivy can finish the current follow command normally.
    PathStallDetector.Status updatePathMotion(PathStallDetector detector, long nowNanos) {
        PathStallDetector.Status status = detector.update(follower.currentPath(), follower.pose(), nowNanos);
        if (status == PathStallDetector.Status.SETTLED) {
            follower.stop();
            follower.drivetrain.stop();
        }
        return status;
    }

    /** Use the same speed-limited launch for route legs and drive calibration. */
    protected Command drive(Path path) {
        // Limiting acceleration against measured speed left the robot stuck at ~1.4% power.
        return follow(follower, path.with(
                Constants.foresightConfig.maxAccelerationConstraint.at(Double.POSITIVE_INFINITY),
                Constants.foresightConfig.maxVelocityConstraint.at(DRIVE_SPEED_INCHES_PER_SECOND)
        ));
    }

    /** Keep collecting for the configured extra time after reaching the end of the path. */
    protected Command intaking(Path path) {
        return intaking(path, AutoMechanisms.INTAKE_AFTER_PATH_SECONDS);
    }

    /** Keep the intake running for extraSeconds after this path only. Use zero to stop at arrival. */
    protected Command intaking(Path path, double extraSeconds) {
        Command start = instant(() -> mechanisms.setIntaking(true));
        Command stop = instant(() -> mechanisms.setIntaking(false));
        if (!Double.isFinite(extraSeconds) || extraSeconds <= 0.0) {
            return sequential(start, drive(path), stop);
        }
        ElapsedTime timer = newMechanismTimer();
        return sequential(
                start,
                drive(path),
                stopForMechanism(),
                Command.build().setStart(timer::reset).setDone(() -> timer.seconds() >= extraSeconds),
                stop);
    }

    /** Deploys the flower ramp servo inside a {@code sequential(...)} auto routine. */
    protected Command deployFlowerRamp() {
        return instant(() -> mechanisms.setFlowerRampDeployed(true));
    }

    /** Retracts the flower ramp servo inside a {@code sequential(...)} auto routine. */
    protected Command retractFlowerRamp() {
        return instant(() -> mechanisms.setFlowerRampDeployed(false));
    }

    // This describes the commanded action. Pinpoint speed shows the actual motion, even in HOLD.
    static String actionLabel(Follower.Mode mode, AutoMechanisms mechanisms, boolean complete) {
        if (complete) return "ROUTE COMPLETE";
        boolean driving = mode == Follower.Mode.FOLLOW || mode == Follower.Mode.MANUAL;
        if (mechanisms != null) {
            if (mechanisms.isShooting()) {
                if (!mechanisms.canShoot()) return "SHOT UNAVAILABLE";
                return mechanisms.isFeeding() ? "SHOOTING - FEEDING" : "SHOOTING - SPIN UP / AIM";
            }
            if (mechanisms.isIntaking()) {
                return driving ? "MOVING + INTAKING" : "INTAKING";
            }
        }
        return driving ? "MOVING" : "WAITING";
    }

    private void addPinpointTelemetry() {
        telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
        telemetry.addData("X pod (forward) raw ticks", pinpoint.getEncoderX());
        telemetry.addData("Y pod (strafe) raw ticks", pinpoint.getEncoderY());
    }
}
