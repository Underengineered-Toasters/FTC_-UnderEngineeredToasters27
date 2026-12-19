package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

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
    private static final double DRIVE_SPEED_INCHES_PER_SECOND = 30.0;

    protected Follower follower;
    protected GoBildaPinpointDriver pinpoint;
    protected AutoMechanisms mechanisms;

    protected abstract AutoAim.Alliance alliance();
    protected abstract Pose startPose();
    protected abstract Command autoRoutine();

    /** Override to arm a single routine that has been checked on the field. */
    protected boolean armed() { return Constants.AUTONOMOUS_ARMED; }

    protected boolean driveOnly() { return false; }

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
        try {
            runArmed();
        } finally {
            follower.stop();
            if (mechanisms != null) mechanisms.stop();
            Scheduler.reset();
        }
    }

    private void runArmed() {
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
        if (isStopRequested()) return;

        // Re-apply the start pose so any nudging during init is discarded.
        follower.setPose(startPose());
        follower.update();

        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            follower.stop();
            while (opModeIsActive()) {
                telemetry.addLine("AUTO ABORTED: Pinpoint is not READY; robot will not move.");
                addPinpointTelemetry();
                telemetry.update();
                idle();
            }
            return;
        }

        schedule(autoRoutine());
        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            telemetry.addData("Follower mode", follower.mode());
            telemetry.addData("x", "%.2f", follower.pose().x());
            telemetry.addData("y", "%.2f", follower.pose().y());
            telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(follower.pose().heading()));
            if (follower.currentPath() != null) {
                telemetry.addData("At end", follower.atParametricEnd());
                telemetry.addData("Path number", follower.pathIndex());
                telemetry.addData("Distance remaining", "%.2f", follower.distanceToEndpoint());
            }
            // follower.update() already refreshed the Pinpoint, so these are current.
            addPinpointTelemetry();
            if (mechanisms != null) {
                mechanisms.update(follower.pose());
                mechanisms.addTelemetry(telemetry);
            }
            telemetry.update();
        }
    }

    /**
     * Stops in place and shoots at the nearest HIVE: spins up to the distance-table RPM while
     * the turret aims, waits for speed + aim + an UPRIGHT HIVE (or the timeout), then runs
     * intake + transfer for a fixed time. A confirmed TIPPED HIVE skips the feed.
     */
    protected Command shoot() {
        return sequential(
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

    /** Use the same speed-limited launch for route legs and drive calibration. */
    protected Command drive(Path path) {
        // Limiting acceleration against measured speed left the robot stuck at ~1.4% power.
        return follow(follower, path.with(
                Constants.foresightConfig.maxAccelerationConstraint.at(Double.POSITIVE_INFINITY),
                Constants.foresightConfig.maxVelocityConstraint.at(DRIVE_SPEED_INCHES_PER_SECOND)
        ));
    }

    /** Follows a path with the intake running, then turns the intake off. */
    protected Command intaking(Path path) {
        return sequential(
                instant(() -> mechanisms.setIntaking(true)),
                drive(path),
                instant(() -> mechanisms.setIntaking(false)));
    }

    private void addPinpointTelemetry() {
        telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
        telemetry.addData("X pod (forward) raw ticks", pinpoint.getEncoderX());
        telemetry.addData("Y pod (strafe) raw ticks", pinpoint.getEncoderY());
    }
}
