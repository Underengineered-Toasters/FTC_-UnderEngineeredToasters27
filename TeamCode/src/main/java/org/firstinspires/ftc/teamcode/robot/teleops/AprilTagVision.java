package org.firstinspires.ftc.teamcode.robot.teleops;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.Collections;
import java.util.List;

public class AprilTagVision {

    public static final String CAMERA_NAME = "AprilTag Cam";
    // The team's monochrome Arducam OV9281 produced black frames in MJPEG.
    public static final Size DEFAULT_CAMERA_RESOLUTION = new Size(640, 480);

    public static final String RED_SCORING  = "RED SCORING";
    public static final String RED_AUDIENCE = "RED AUDIENCE";
    public static final String BLUE_AUDIENCE = "BLUE AUDIENCE";
    public static final String BLUE_SCORING  = "BLUE SCORING";

    // SDK BIOBUZZ cluster members: primary = scoring, secondary = audience for red.
    public static final int[] RED_TAGS_PRIMARY   = {30, 31, 32, 33};
    public static final int[] RED_TAGS_SECONDARY = {34, 35, 36, 37};

    // SDK BIOBUZZ cluster members: primary = audience, secondary = scoring for blue.
    public static final int[] BLUE_TAGS_PRIMARY   = {38, 39, 40, 41};
    public static final int[] BLUE_TAGS_SECONDARY = {42, 43, 44, 45};

    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;
    private ArducamExposure exposure;
    private String initError;

    public void init(HardwareMap hardwareMap) {
        init(hardwareMap, DEFAULT_CAMERA_RESOLUTION);
    }

    public void init(HardwareMap hardwareMap, Size resolution) {

        close();
        initError = null;
        try {
            WebcamName camera = hardwareMap.tryGet(WebcamName.class, CAMERA_NAME);
            if (camera == null || !camera.isAttached()) {
                initError = camera == null ? "Not configured" : "Disconnected";
                return;
            }
            aprilTag = new AprilTagProcessor.Builder()
                    .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .build();
            exposure = new ArducamExposure();
            VisionPortal.Builder portal = new VisionPortal.Builder()
                    .setCamera(camera)
                    .setStreamFormat(VisionPortal.StreamFormat.YUY2)
                    .addProcessor(exposure)
                    .addProcessor(aprilTag);
            if (resolution != null) portal.setCameraResolution(resolution);
            visionPortal = portal.build();
        } catch (RuntimeException e) {
            initError = "Open failed: " + e.getClass().getSimpleName();
            close();
        }
    }

    private boolean streaming() {
        if (getCameraState() != VisionPortal.CameraState.STREAMING) return false;
        exposure.update(visionPortal);
        return true;
    }

    public String getCameraStatus() {
        return CAMERA_NAME + " / " + (initError == null ? getCameraState().toString() : initError);
    }

    public String getExposureStatus() {
        return exposure == null ? "Unavailable" : exposure.status();
    }

    public List<AprilTagDetection> getDetections() {
        return streaming() ? aprilTag.getDetections() : Collections.emptyList();
    }

    /** Detections from a frame not returned before, or null when no new frame has been processed. */
    public List<AprilTagDetection> getFreshDetections() {
        if (!streaming()) return null;
        return aprilTag.getFreshDetections();
    }

    public AprilTagDetection findTagByName(String name) {
        for (AprilTagDetection detection : getDetections()) {
            if (name != null
                    && name.equals(AprilTagTargets.nameOf(detection)) && detection.ftcPose != null) {
                return detection;
            }
        }
        return null;
    }

    public AprilTagDetection findTagInGroup(int[] tagIds) {
        for (AprilTagDetection detection : getDetections()) {
            if (detection.ftcPose != null) {
                for (int id : tagIds) {
                    if (AprilTagTargets.matchesId(detection, id)) {
                        return detection;
                    }
                }
            }
        }
        return null;
    }

    public VisionPortal.CameraState getCameraState() {
        return visionPortal == null ? VisionPortal.CameraState.ERROR : visionPortal.getCameraState();
    }

    public double getFps() {
        return visionPortal == null ? 0.0 : visionPortal.getFps();
    }

    public CameraStreamSource getCameraSource() {
        return visionPortal;
    }

    public void close() {
        VisionPortal portal = visionPortal;
        visionPortal = null;
        aprilTag = null;
        exposure = null;
        if (portal != null) portal.close();
    }
}
