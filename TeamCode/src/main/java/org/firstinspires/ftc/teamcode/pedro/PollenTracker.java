// Disabled until PollenVision.java is restored.
// package org.firstinspires.ftc.teamcode.pedro;
//
// import com.pedropathing.follower.Follower;
// import com.pedropathing.math.Pose;
// import com.acmerobotics.dashboard.FtcDashboard;
// import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
// import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
// import com.qualcomm.robotcore.util.Range;
//
// import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
// import org.firstinspires.ftc.vision.VisionPortal;
// import org.firstinspires.ftc.vision.opencv.Circle;
//
// /** Tracks the largest circular yellow object in the webcam view. */
// @TeleOp(name = "Pollen Tracker", group = "Vision")
// public class PollenTracker extends LinearOpMode {
//     // Replace with the radius reported by telemetry when the pollen is exactly 12 inches away.
//     private static final double TARGET_RADIUS_AT_12_INCHES = 30.0;
//     private static final double RADIUS_DEADBAND = 3.0;
//     private static final double TURN_KP = 0.85;
//     private static final double MAX_TURN = 0.35;
//     private static final double FORWARD_POWER = 0.22;
//     private static final double REVERSE_POWER = 0.16;
//
//     @Override
//     public void runOpMode() {
//         Follower follower = Constants.create(hardwareMap);
//         PollenVision pollen = new PollenVision(
//                 hardwareMap.get(WebcamName.class, PollenVision.CAMERA_NAME), true);
//         VisionPortal portal = pollen.portal();
//         boolean dashboardStreamStarted = false;
//         try {
//             FtcDashboard.getInstance().startCameraStream(portal, 30);
//             dashboardStreamStarted = true;
//         } catch (Exception ignored) {
//             // Keep pollen tracking available if Dashboard streaming is unavailable.
//         }
//
//         telemetry.addLine("Pollen Tracker is ready.");
//         telemetry.addLine("A enables/disables tracking. B stops it immediately.");
//         telemetry.addLine("Robot stops whenever it loses the yellow ball.");
//         telemetry.update();
//
//         waitForStart();
//         if (isStopRequested()) {
//             stopDashboardCameraStream(dashboardStreamStarted);
//             pollen.close();
//             follower.stop();
//             return;
//         }
//
//         follower.setPose(Pose.zero());
//         boolean enabled = false;
//         boolean previousA = false;
//
//         try {
//             while (opModeIsActive()) {
//                 if (gamepad1.a && !previousA) enabled = !enabled;
//                 previousA = gamepad1.a;
//                 if (gamepad1.b) enabled = false;
//
//                 Circle circle = pollen.largestPollen();
//                 if (enabled && circle != null) {
//                     double horizontalError = 2.0 * circle.getX() / PollenVision.FRAME_WIDTH - 1.0;
//                     double turn = Range.clip(-horizontalError * TURN_KP, -MAX_TURN, MAX_TURN);
//                     double radiusError = TARGET_RADIUS_AT_12_INCHES - circle.getRadius();
//                     double forward = 0.0;
//
//                     if (Math.abs(horizontalError) < 0.18) {
//                         if (radiusError > RADIUS_DEADBAND) forward = FORWARD_POWER;
//                         if (radiusError < -RADIUS_DEADBAND) forward = -REVERSE_POWER;
//                     }
//
//                     follower.manual(forward, 0.0, turn);
//                     telemetry.addData("Pollen center", "%.0f, %.0f", circle.getX(), circle.getY());
//                     telemetry.addData("Pollen radius (px)", "%.1f", circle.getRadius());
//                     telemetry.addData("Estimated range (in)", "%.1f",
//                             TARGET_RADIUS_AT_12_INCHES * 12.0 / circle.getRadius());
//                     telemetry.addData("Drive", "%.2f  Turn %.2f", forward, turn);
//                 } else {
//                     follower.manual(0.0, 0.0, 0.0);
//                     telemetry.addData("Pollen", circle == null ? "not found - stopped" : "tracking disabled");
//                 }
//
//                 follower.update();
//                 telemetry.addData("Tracking", enabled ? "ENABLED" : "DISABLED");
//                 telemetry.addData("Camera", portal.getCameraState());
//                 telemetry.addLine("A toggle | B emergency stop");
//                 telemetry.update();
//                 idle();
//             }
//         } finally {
//             follower.stop();
//             stopDashboardCameraStream(dashboardStreamStarted);
//             pollen.close();
//         }
//     }
//
//     private static void stopDashboardCameraStream(boolean started) {
//         if (started) {
//             try {
//                 FtcDashboard.getInstance().stopCameraStream();
//             } catch (Exception ignored) {
//                 // The camera portal must still close if Dashboard shutdown fails.
//             }
//         }
//     }
// }
