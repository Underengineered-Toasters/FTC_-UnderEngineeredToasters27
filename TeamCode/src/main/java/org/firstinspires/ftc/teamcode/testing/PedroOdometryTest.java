package org.firstinspires.ftc.teamcode.testing; // Package

import androidx.emoji2.text.flatbuffer.Constants;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.DualShooterKinemat;

@TeleOp(name = "Pedro Odometry Test", group = "Testing")
public class PedroOdometryTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry.addLine("Ready to initialize odometry.");
        telemetry.update();
        Follower follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(0, 0, 0));

        waitForStart();

        while (opModeIsActive()) {
            telemetry.addData("Status", "Running");
            telemetry.update();
            follower.update();
            telemetry.addData("X", follower.getPose().getX());
            telemetry.addData("Y", telemetry.getPose().getY());
            telemetry.addData("Heading (deg)", Math.toDegrees(follower.getPose().getHeading()));
        }
    }
}

