package org.firstinspires.ftc.teamcode.robot;

import android.util.Size;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

/**
 * Displays the FTC SDK's AprilTag-derived robot pose using a camera configured as Webcam 2.
 * This leaves Webcam 1 available for pollen tracking. It is camera-model independent once the
 * matching lens intrinsics and physical camera mounting dimensions are entered below.
 */
@TeleOp(name = "AprilTag Field Localization", group = "Calibration")
@Config
public class AprilTagFieldLocalization extends LinearOpMode {
    public static String WEBCAM_NAME = "Webcam 2";
    public static int CAMERA_WIDTH = 640;
    public static int CAMERA_HEIGHT = 480;

    // Lens-center position measured from the robot center: +X right, +Y forward, +Z up (inches).
    public static double CAMERA_X_INCHES = 0.0;
    public static double CAMERA_Y_INCHES = 0.0;
    public static double CAMERA_Z_INCHES = 0.0;

    // Camera mounting orientation. A normally horizontal, forward-facing camera uses pitch -90.
    public static double CAMERA_YAW_DEGREES = 0.0;
    public static double CAMERA_PITCH_DEGREES = -90.0;
    public static double CAMERA_ROLL_DEGREES = 0.0;

    // Leave false until this exact camera/resolution has been calibrated.
    public static boolean USE_CUSTOM_INTRINSICS = false;
    public static double FX = 0.0;
    public static double FY = 0.0;
    public static double CX = 0.0;
    public static double CY = 0.0;

    @Override
    public void runOpMode() {
        Position cameraPosition = new Position(DistanceUnit.INCH,
                CAMERA_X_INCHES, CAMERA_Y_INCHES, CAMERA_Z_INCHES, 0);
        YawPitchRollAngles cameraOrientation = new YawPitchRollAngles(AngleUnit.DEGREES,
                CAMERA_YAW_DEGREES, CAMERA_PITCH_DEGREES, CAMERA_ROLL_DEGREES, 0);

        AprilTagProcessor.Builder processorBuilder = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setCameraPose(cameraPosition, cameraOrientation);
        if (USE_CUSTOM_INTRINSICS) {
            processorBuilder.setLensIntrinsics(FX, FY, CX, CY);
        }
        AprilTagProcessor aprilTag = processorBuilder.build();

        VisionPortal portal;
        try {
            portal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, WEBCAM_NAME))
                    .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                    .addProcessor(aprilTag)
                    .build();
        } catch (RuntimeException error) {
            telemetry.addData("Camera error", "Check that %s is configured as a Webcam", WEBCAM_NAME);
            telemetry.update();
            waitForStart();
            return;
        }

        telemetry.addLine("AprilTag field localization ready.");
        telemetry.addData("Camera", WEBCAM_NAME);
        telemetry.addData("Resolution", "%d x %d", CAMERA_WIDTH, CAMERA_HEIGHT);
        telemetry.addData("Calibration", USE_CUSTOM_INTRINSICS ? "custom intrinsics" : "SDK/default intrinsics");
        telemetry.addLine("Position the robot so a current-game AprilTag is clearly visible.");
        telemetry.update();
        waitForStart();

        try {
            while (opModeIsActive()) {
                List<AprilTagDetection> detections = aprilTag.getDetections();
                AprilTagSingleDetection best = null;
                for (AprilTagDetection detection : detections) {
                    if (detection instanceof AprilTagSingleDetection
                            && ((AprilTagSingleDetection) detection).metadata != null) {
                        best = (AprilTagSingleDetection) detection;
                        break;
                    }
                }

                telemetry.addData("Tags detected", detections.size());
                telemetry.addData("Camera state", portal.getCameraState());
                telemetry.addData("Camera resolution", "%d x %d", CAMERA_WIDTH, CAMERA_HEIGHT);
                telemetry.addData("Camera mount (in)", "X %.2f  Y %.2f  Z %.2f",
                        CAMERA_X_INCHES, CAMERA_Y_INCHES, CAMERA_Z_INCHES);
                telemetry.addData("Camera orientation (deg)", "Yaw %.1f  Pitch %.1f  Roll %.1f",
                        CAMERA_YAW_DEGREES, CAMERA_PITCH_DEGREES, CAMERA_ROLL_DEGREES);
                telemetry.addData("Lens calibration", USE_CUSTOM_INTRINSICS
                        ? String.format("FX %.2f  FY %.2f  CX %.2f  CY %.2f", FX, FY, CX, CY)
                        : "not entered - using SDK/default calibration");
                if (best == null) {
                    telemetry.addLine("No known field AprilTag visible.");
                } else {
                    Position robotPosition = best.robotPose.getPosition();
                    YawPitchRollAngles robotOrientation = best.robotPose.getOrientation();
                    telemetry.addData("Tag", "%d: %s", best.id, best.metadata.name);
                    telemetry.addData("Robot field X (in)", "%.1f", robotPosition.x);
                    telemetry.addData("Robot field Y (in)", "%.1f", robotPosition.y);
                    telemetry.addData("Robot field heading (deg)", "%.1f",
                            robotOrientation.getYaw(AngleUnit.DEGREES));
                    telemetry.addData("Range to tag (in)", "%.1f", best.ftcPose.range);
                    telemetry.addData("Bearing to tag (deg)", "%.1f", best.ftcPose.bearing);
                }
                telemetry.update();
                sleep(20);
            }
        } finally {
            portal.close();
        }
    }
}
