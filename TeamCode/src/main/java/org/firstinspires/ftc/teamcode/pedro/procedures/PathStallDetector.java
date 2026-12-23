package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** Reports a stall when a path is active but the robot has not moved for TIMEOUT_SECONDS. */
final class PathStallDetector {
    static final double TIMEOUT_SECONDS = 3.0;
    private static final double MOVED_INCHES = 0.25;
    private static final double MOVED_RADIANS = Math.toRadians(2.0);

    private Path lastPath;
    private Pose anchor;
    private long anchorNanos;

    boolean stalled(Path path, Pose pose, long nowNanos) {
        if (path == null || path != lastPath || anchor == null || moved(pose)) {
            lastPath = path;
            anchor = pose;
            anchorNanos = nowNanos;
            return false;
        }
        return (nowNanos - anchorNanos) / 1e9 >= TIMEOUT_SECONDS;
    }

    private boolean moved(Pose pose) {
        double turn = Math.IEEEremainder(pose.heading() - anchor.heading(), 2.0 * Math.PI);
        return pose.distance(anchor) > MOVED_INCHES || Math.abs(turn) > MOVED_RADIANS;
    }
}
