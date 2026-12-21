package org.firstinspires.ftc.teamcode.testing;

import android.util.Size;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.firstinspires.ftc.teamcode.pedro.procedures.AutoAim;
import org.firstinspires.ftc.teamcode.pedro.procedures.HiveTracker;
import org.firstinspires.ftc.teamcode.robot.teleops.AprilTagTargets;
import org.firstinspires.ftc.teamcode.robot.teleops.AprilTagVision;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;

import java.util.List;

@Config
@TeleOp(name = "AprilTag Test", group = "Vision")
public class AprilTagTestOpMode extends LinearOpMode {

    // Set before INIT. The Arducam uses 640 x 480 YUY2 by default.
    public static int CAMERA_WIDTH = AprilTagVision.DEFAULT_CAMERA_RESOLUTION.getWidth();
    public static int CAMERA_HEIGHT = AprilTagVision.DEFAULT_CAMERA_RESOLUTION.getHeight();

    private final AprilTagVision vision = new AprilTagVision();
    private final HiveTracker red = new HiveTracker(AutoAim.Alliance.RED);
    private final HiveTracker blue = new HiveTracker(AutoAim.Alliance.BLUE);

    @Override
    public void runOpMode() {
        Size resolution = new Size(CAMERA_WIDTH, CAMERA_HEIGHT);
        vision.init(hardwareMap, resolution);
        FtcDashboard dashboard = FtcDashboard.getInstance();
        CameraStreamSource cameraSource = vision.getCameraSource();
        boolean streamRequested = dashboard != null && cameraSource != null;
        try {
            if (streamRequested) {
                dashboard.startCameraStream(cameraSource, 15);
            }

            while (!isStarted() && !isStopRequested()) {
                showDetections(resolution);
                sleep(50);
            }

            waitForStart();
            while (opModeIsActive()) {
                showDetections(resolution);
                sleep(50);
            }
        } finally {
            try {
                if (streamRequested) {
                    dashboard.stopCameraStream();
                }
            } finally {
                vision.close();
            }
        }
    }

    private void showDetections(Size resolution) {
        List<AprilTagDetection> fresh = vision.getFreshDetections();
        long now = System.nanoTime();
        red.update(now, vision.getCameraState(), fresh);
        blue.update(now, vision.getCameraState(), fresh);
        List<AprilTagDetection> detections = vision.getDetections();
        telemetry.addData("Requested Resolution", "%d x %d",
                resolution.getWidth(), resolution.getHeight());
        telemetry.addData("Camera", vision.getCameraStatus());
        telemetry.addData("YUY2 exposure", vision.getExposureStatus());
        telemetry.addData("Red HIVE", red.status());
        telemetry.addData("Blue HIVE", blue.status());
        telemetry.addData("Camera FPS", "%.1f", vision.getFps());
        telemetry.addData("AprilTag Detections", detections.size());

        for (AprilTagDetection detection : detections) {
            telemetry.addLine(String.format("%s (%s)",
                    AprilTagTargets.nameOf(detection), AprilTagTargets.identityOf(detection)));
            AprilTagPoseFtc pose = detection.ftcPose;
            if (pose == null) {
                telemetry.addLine("Pose unavailable");
                continue;
            }

            // The FTC pose is relative to the camera. X and Y lie in its horizontal plane
            // when the camera is mounted level.
            telemetry.addData("Camera X / Y / Z (in)", "%.1f / %.1f / %.1f", pose.x, pose.y, pose.z);
            telemetry.addData("Camera X–Y Distance (in)", "%.1f", Math.hypot(pose.x, pose.y));
            telemetry.addData("Bearing (deg)", "%.1f", pose.bearing);
            telemetry.addData("Yaw / Pitch / Roll (deg)", "%.1f / %.1f / %.1f",
                    pose.yaw, pose.pitch, pose.roll);
        }

        telemetry.update();
    }
}
