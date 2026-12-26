package org.firstinspires.ftc.teamcode.pedro.procedures;

import org.firstinspires.ftc.teamcode.robot.teleops.AprilTagTargets;
import org.firstinspires.ftc.teamcode.robot.teleops.HiveTipDetector;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;
import java.util.Locale;

public class HiveTracker {
    private final AutoAim.Alliance alliance;
    private HiveTipDetector tipDetector = new HiveTipDetector();
    private String trackedCluster;
    private HiveTipDetector.State hiveState = HiveTipDetector.State.UNKNOWN;
    private double hiveTiltDeg = 0.0;

    public HiveTracker(AutoAim.Alliance alliance) {
        this.alliance = alliance;
    }

    public void update(long nowNanos, VisionPortal.CameraState cameraState, List<AprilTagDetection> freshDetections) {
        AprilTagDetection tag = freshDetections == null ? null : findAllianceHiveTag(freshDetections);
        if (tag != null) {
            String cluster = AprilTagTargets.identityOf(tag);
            if (!cluster.equals(trackedCluster)) {
                // Each cluster must supply its own consecutive confirmation frames.
                tipDetector = new HiveTipDetector();
                trackedCluster = cluster;
            }
        }
        HiveTipDetector.Sample sample = tag == null || tag.ftcPose == null ? null : new HiveTipDetector.Sample(
                tag.ftcPose.pitch, tag.ftcPose.roll, tag.ftcPose.yaw, tag.frameAcquisitionNanoTime);
        HiveTipDetector.Output hiveOutput = tipDetector.update(nowNanos,
                cameraState == VisionPortal.CameraState.STREAMING,
                cameraState == VisionPortal.CameraState.ERROR,
                freshDetections != null, sample);
        this.hiveState = hiveOutput.state;
        this.hiveTiltDeg = hiveOutput.tiltDeg;
    }

    public HiveTipDetector.State state() {
        return hiveState;
    }

    public double tiltDeg() {
        return hiveTiltDeg;
    }

    public String status() {
        return String.format(Locale.US, "%s / %s (tilt %.1f deg)",
                hiveState == HiveTipDetector.State.UNKNOWN ? "Unconfirmed" : trackedCluster, hiveState, hiveTiltDeg);
    }

    private AprilTagDetection findAllianceHiveTag(List<AprilTagDetection> detections) {
        if (detections == null) return null;
        AprilTagDetection fallback = null;
        for (AprilTagDetection detection : detections) {
            if (detection.ftcPose == null) continue;
            for (int id : alliance.hiveTagIds) {
                if (!AprilTagTargets.matchesId(detection, id)) continue;
                if (AprilTagTargets.identityOf(detection).equals(trackedCluster)) return detection;
                if (fallback == null) fallback = detection;
                break;
            }
        }
        return fallback;
    }
}
