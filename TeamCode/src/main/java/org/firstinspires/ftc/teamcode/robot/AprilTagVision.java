package org.firstinspires.ftc.teamcode.robot;

import android.util.Size;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.Collections;
import java.util.List;

public class AprilTagVision {

    /** A measured robot pose in the official FTC field frame (field center is 0, 0). */
    public static final class FieldPose {
        public final double xInches;
        public final double yInches;
        public final double headingRadians;
        public final double rangeInches;
        public final int tagId;
        public final String tagName;

        private FieldPose(double xInches, double yInches, double headingRadians,
                          double rangeInches, int tagId, String tagName) {
            this.xInches = xInches;
            this.yInches = yInches;
            this.headingRadians = headingRadians;
            this.rangeInches = rangeInches;
            this.tagId = tagId;
            this.tagName = tagName;
        }
    }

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

    public void init(HardwareMap hardwareMap) {
        // These same values are displayed and tuned in the separate "AprilTag Field
        // Localization" OpMode. Webcam 1 remains reserved for pollen tracking.
        Position cameraPosition = new Position(DistanceUnit.INCH,
                AprilTagFieldLocalization.CAMERA_X_INCHES,
                AprilTagFieldLocalization.CAMERA_Y_INCHES,
                AprilTagFieldLocalization.CAMERA_Z_INCHES, 0);
        YawPitchRollAngles cameraOrientation = new YawPitchRollAngles(AngleUnit.DEGREES,
                AprilTagFieldLocalization.CAMERA_YAW_DEGREES,
                AprilTagFieldLocalization.CAMERA_PITCH_DEGREES,
                AprilTagFieldLocalization.CAMERA_ROLL_DEGREES, 0);

        AprilTagProcessor.Builder processorBuilder = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setCameraPose(cameraPosition, cameraOrientation);
        if (AprilTagFieldLocalization.USE_CUSTOM_INTRINSICS) {
            processorBuilder.setLensIntrinsics(AprilTagFieldLocalization.FX,
                    AprilTagFieldLocalization.FY, AprilTagFieldLocalization.CX,
                    AprilTagFieldLocalization.CY);
        }
        aprilTag = processorBuilder.build();

        // "Webcam 2" must match the name in Driver Station configuration.
        try {
            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class,
                            AprilTagFieldLocalization.WEBCAM_NAME))
                    .setCameraResolution(new Size(AprilTagFieldLocalization.CAMERA_WIDTH,
                            AprilTagFieldLocalization.CAMERA_HEIGHT))
                    .addProcessor(aprilTag)
                    .build();
        } catch (Exception e) {
            visionPortal = null;
        }
    }

    public List<AprilTagDetection> getDetections() {
        if (aprilTag == null) return Collections.emptyList();
        return aprilTag.getDetections();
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

    /**
     * Returns the closest known AprilTag's estimate of the ROBOT pose on the field.
     * The FTC game tag library supplies the tag's official field coordinate, while the
     * calibrated camera pose tells the SDK where the robot center is relative to the camera.
     */
    public FieldPose getBestFieldPose() {
        AprilTagSingleDetection best = null;
        for (AprilTagDetection detection : getDetections()) {
            if (!(detection instanceof AprilTagSingleDetection)) continue;
            AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
            if (single.metadata == null || single.robotPose == null || single.ftcPose == null) continue;
            if (best == null || single.ftcPose.range < best.ftcPose.range) {
                best = single;
            }
        }
        if (best == null) return null;

        Position position = best.robotPose.getPosition();
        double headingRadians = best.robotPose.getOrientation().getYaw(AngleUnit.RADIANS);
        return new FieldPose(position.x, position.y, headingRadians, best.ftcPose.range,
                best.id, best.metadata.name);
    }

    public CameraStreamSource getCameraSource() {
        return visionPortal;
    }

    public void close() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}
