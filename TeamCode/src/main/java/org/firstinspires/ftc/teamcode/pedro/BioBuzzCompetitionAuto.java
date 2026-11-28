
package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "BIOBUZZ Alliance Autonomous", group = "Competition")
public class BioBuzzCompetitionAuto extends LinearOpMode {

    // =========================================================
    // CONFIGURATION
    // =========================================================

    // AUTO is 30 seconds. Stop the routine early to leave a buffer.
    private static final double AUTO_TIMEOUT_SECONDS = 27.0;

    // ---------------------------------------------------------
    // STARTING POSES
    //
    // IMPORTANT:
    // These are PLACEHOLDER values.
    // Replace them with the measured center position and heading
    // of your robot at its actual starting location.
    //
    // Coordinates are in inches.
    // Headings are in degrees.
    // ---------------------------------------------------------

    private static final double BLUE_START_X = 108.0;
    private static final double BLUE_START_Y = 9.0;
    private static final double BLUE_START_HEADING = 90.0;

    private static final double RED_START_X = 36.0;
    private static final double RED_START_Y = 9.0;
    private static final double RED_START_HEADING = 90.0;

    // ---------------------------------------------------------
    // TARGET COORDINATES
    //
    // Each target is the center of its supplied coordinate
    // domain. These are navigation waypoints, not verified
    // scoring-element contact positions.
    // ---------------------------------------------------------

    // Blue target regions:
    // X: 81 to 135
    // Bottom Y: 10.3 to 44.7
    // Top Y: 96.8 to 133.7

    private static final Pose BLUE_BOTTOM =
            new Pose(108.0, 27.5, Math.toRadians(90));

    private static final Pose BLUE_TOP =
            new Pose(108.0, 115.25, Math.toRadians(90));

    // Red target regions:
    // X: 9 to 63
    // Bottom Y: 10.3 to 44.7
    // Top Y: 96.8 to 133.7

    private static final Pose RED_BOTTOM =
            new Pose(36.0, 27.5, Math.toRadians(90));

    private static final Pose RED_TOP =
            new Pose(36.0, 115.25, Math.toRadians(90));

    private enum Alliance {
        BLUE,
        RED
    }

    // =========================================================
    // MAIN AUTONOMOUS ROUTINE
    // =========================================================

    @Override
    public void runOpMode() {

        // Initialize Pedro using your existing team Constants.
        Follower follower = Constants.create(hardwareMap); //Most Important Line

        Alliance selectedAlliance = Alliance.BLUE;

        // -----------------------------------------------------
        // ALLIANCE SELECTION DURING INIT
        //
        // X = Blue
        // B = Red
        //
        // Blue is selected by default.
        // -----------------------------------------------------

        while (!isStarted() && !isStopRequested()) {

            if (gamepad1.x) {
                selectedAlliance = Alliance.BLUE;
            }

            if (gamepad1.b) {
                selectedAlliance = Alliance.RED;
            }

            telemetry.addLine("BIOBUZZ COMPETITION AUTONOMOUS");
            telemetry.addLine("------------------------------");

            telemetry.addData("Selected Alliance", selectedAlliance);
            telemetry.addLine("");

            telemetry.addLine("Press X for BLUE");
            telemetry.addLine("Press B for RED");

            telemetry.addLine("");
            telemetry.addLine("Robot will visit:");

            if (selectedAlliance == Alliance.BLUE) {
                telemetry.addLine("1. Blue Bottom");
                telemetry.addLine("2. Blue Top");
            } else {
                telemetry.addLine("1. Red Bottom");
                telemetry.addLine("2. Red Top");
            }

            telemetry.update();
            idle();
        }

        if (isStopRequested()) {
            follower.stop();
            return;
        }

        // -----------------------------------------------------
        // SELECT STARTING POSE AND TARGETS
        // -----------------------------------------------------

        Pose startPose;
        Pose firstTarget;
        Pose secondTarget;

        if (selectedAlliance == Alliance.BLUE) {

            startPose = new Pose(
                    BLUE_START_X,
                    BLUE_START_Y,
                    Math.toRadians(BLUE_START_HEADING)
            );

            firstTarget = BLUE_BOTTOM;
            secondTarget = BLUE_TOP;

        } else {

            startPose = new Pose(
                    RED_START_X,
                    RED_START_Y,
                    Math.toRadians(RED_START_HEADING)
            );

            firstTarget = RED_BOTTOM;
            secondTarget = RED_TOP;
        }

        // Set the localization system's initial field pose.
        follower.setPose(startPose);

        // -----------------------------------------------------
        // BUILD AUTONOMOUS PATH
        // -----------------------------------------------------

        // Path 1: Starting position to bottom target.
        Path pathToBottom = Paths.line(
                startPose,
                firstTarget
        );

        // Path 2: Bottom target to top target.
        Path pathToTop = Paths.line(
                firstTarget,
                secondTarget
        );

        // Combine both paths into one continuous route.
        Path completeRoute = Paths.path(
                pathToBottom,
                pathToTop
        );

        telemetry.addLine("AUTONOMOUS INITIALIZED");
        telemetry.addData("Alliance", selectedAlliance);
        telemetry.addData("Starting X", startPose.x());
        telemetry.addData("Starting Y", startPose.y());
        telemetry.addData("First Target X", firstTarget.x());
        telemetry.addData("First Target Y", firstTarget.y());
        telemetry.addData("Second Target X", secondTarget.x());
        telemetry.addData("Second Target Y", secondTarget.y());
        telemetry.addLine("Waiting for start...");
        telemetry.update();

        // Wait for the official autonomous start signal.
        waitForStart();

        if (isStopRequested()) {
            follower.stop();
            return;
        }

        // =====================================================
        // EXECUTE AUTONOMOUS ROUTE
        // =====================================================

        ElapsedTime autonomousTimer = new ElapsedTime();
        autonomousTimer.reset();

        try {

            // Begin following the complete route.
            follower.follow(completeRoute);

            // Continuously update Pedro while the robot moves.
            while (
                    opModeIsActive()
                            && follower.isBusy()
                            && autonomousTimer.seconds()
                            < AUTO_TIMEOUT_SECONDS
            ) {

                follower.update();

                Pose currentPose = follower.pose();

                telemetry.addLine("BIOBUZZ AUTONOMOUS RUNNING");
                telemetry.addData("Alliance", selectedAlliance);

                telemetry.addData(
                        "Elapsed Time",
                        "%.2f seconds",
                        autonomousTimer.seconds()
                );

                telemetry.addData(
                        "Remaining Time",
                        "%.2f seconds",
                        AUTO_TIMEOUT_SECONDS - autonomousTimer.seconds()
                );

                telemetry.addLine("------------------------------");

                telemetry.addData(
                        "Current X",
                        "%.2f",
                        currentPose.x()
                );

                telemetry.addData(
                        "Current Y",
                        "%.2f",
                        currentPose.y()
                );

                telemetry.addData(
                        "Current Heading",
                        "%.2f degrees",
                        Math.toDegrees(currentPose.heading())
                );

                telemetry.addData(
                        "Distance to Endpoint",
                        "%.2f inches",
                        follower.distanceToEndpoint()
                );

                telemetry.addData(
                        "Follower Busy",
                        follower.isBusy()
                );

                telemetry.update();

                idle();
            }

        } finally {

            // Always stop the drivetrain when the routine ends,
            // is interrupted, or reaches its time limit.
            follower.stop();
        }
        //
        // =====================================================
        // FINAL STATUS
        // =====================================================

        Pose finalPose = follower.pose();

        telemetry.addLine("AUTONOMOUS ROUTINE FINISHED");
        telemetry.addData("Alliance", selectedAlliance);

        telemetry.addData(
                "Total Time",
                "%.2f seconds",
                autonomousTimer.seconds()
        );

        telemetry.addData(
                "Final X",
                "%.2f",
                finalPose.x()
        );

        telemetry.addData(
                "Final Y",
                "%.2f",
                finalPose.y()
        );

        telemetry.addData(
                "Final Heading",
                "%.2f degrees",
                Math.toDegrees(finalPose.heading())
        );

        telemetry.addLine("Drivetrain stopped.");
        telemetry.update();

        // Keep the OpMode alive until the Driver Station stops it.
        while (opModeIsActive()) {
            idle();
        }
    }
}
