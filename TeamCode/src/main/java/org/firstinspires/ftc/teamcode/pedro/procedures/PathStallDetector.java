package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** Monitors Pinpoint motion only while Pedro is following a path. */
final class PathStallDetector {
    enum Status { TRACKING, SETTLED, STALLED }

    static final double TIMEOUT_SECONDS = 2.0;
    // Blue Four can settle 0.80 in short. Allow an inch only after motion stops with heading aligned.
    static final double ENDPOINT_TOLERANCE_INCHES = 1.0;
    private static final double END_HEADING_TOLERANCE_DEG = 5.0;
    private static final long SETTLE_NANOS = 250_000_000L;
    private static final double MIN_DISTANCE_INCHES = 0.10;
    private static final double MIN_TURN_DEGREES = 2.0;

    private Path activePath;
    private Pose reference;
    private long lastMotionNanos;

    Status update(Path path, Pose pose, long nowNanos) {
        if (path == null) {
            activePath = null;
            return Status.TRACKING;
        }

        // Accumulate slow motion and give even the 0.20-inch intake legs a chance to move.
        if (path != activePath || moved(pose)) {
            activePath = path;
            reference = pose;
            lastMotionNanos = nowNanos;
            return Status.TRACKING;
        }

        long stillNanos = nowNanos - lastMotionNanos;
        if (stillNanos >= SETTLE_NANOS && nearEndpoint(pose, path.endPose())) {
            return Status.SETTLED;
        }
        return stillNanos >= TIMEOUT_SECONDS * 1e9 ? Status.STALLED : Status.TRACKING;
    }

    private static boolean nearEndpoint(Pose pose, Pose target) {
        double headingError = Math.toDegrees(target.heading() - pose.heading());
        return pose.distance(target) <= ENDPOINT_TOLERANCE_INCHES
                && Math.abs(AutoAim.wrapDeg(headingError)) <= END_HEADING_TOLERANCE_DEG;
    }

    private boolean moved(Pose pose) {
        double turn = Math.toDegrees(pose.heading() - reference.heading());
        return pose.distance(reference) >= MIN_DISTANCE_INCHES
                || Math.abs(AutoAim.wrapDeg(turn)) >= MIN_TURN_DEGREES;
    }
}
