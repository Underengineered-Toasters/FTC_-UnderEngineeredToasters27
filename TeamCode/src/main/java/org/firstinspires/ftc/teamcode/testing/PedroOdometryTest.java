package org.firstinspires.ftc.teamcode.testing;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Read-only Pedro pose display (no driving). */
@TeleOp(name = "Pedro Odometry Test", group = "Testing")
public class PedroOdometryTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry.addLine("Ready to initialize odometry.");
        telemetry.update();
        Follower follower = Constants.create(hardwareMap);

        waitForStart();
        follower.setPose(Pose.zero());

        while (opModeIsActive()) {
            follower.update();
            Pose pose = follower.pose();
            telemetry.addData("Status", "Running");
            telemetry.addData("X", "%.2f", pose.x());
            telemetry.addData("Y", "%.2f", pose.y());
            telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
            telemetry.update();
        }
        follower.stop();
    }
}
