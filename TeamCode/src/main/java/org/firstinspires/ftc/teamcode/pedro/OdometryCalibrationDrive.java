package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/** Manual mecanum drive with live two-wheel Pedro odometry. */
@TeleOp(name = "Odometry Calibration Drive", group = "Calibration")
public class OdometryCalibrationDrive extends LinearOpMode {
    private static final double DRIVE_SPEED = 0.75;
    private static final double SLOW_SPEED = 0.35;

    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);
        // These raw readings make wiring/configuration failures obvious while checking odometry.
        DcMotorEx forwardOdo = hardwareMap.get(DcMotorEx.class, "forwardOdo");
        DcMotorEx strafeOdo = hardwareMap.get(DcMotorEx.class, "strafeOdo");

        telemetry.addLine("Start sets the current robot pose to (0, 0, 0).");
        telemetry.addLine("Left stick: drive/strafe. Right stick X: turn. Left bumper: slow.");
        telemetry.addLine("A: reset the current pose to (0, 0, 0).");
        telemetry.update();
        waitForStart();

        if (isStopRequested()) {
            follower.stop();
            return;
        }

        follower.setPose(Pose.zero());
        boolean previousA = false;

        try {
            while (opModeIsActive()) {
                boolean resetRequested = gamepad1.a && !previousA;
                previousA = gamepad1.a;
                if (resetRequested) follower.setPose(Pose.zero());

                double speed = gamepad1.left_bumper ? SLOW_SPEED : DRIVE_SPEED;
                double forward = -gamepad1.left_stick_y * speed;
                // Pedro's positive strafe is left; the gamepad's positive X is right.
                double strafe = -gamepad1.left_stick_x * speed;
                double turn = -gamepad1.right_stick_x * speed;
                follower.manual(forward, strafe, turn);
                follower.update();

                Pose pose = follower.pose();
                telemetry.addData("X (forward, in)", "%.2f", pose.x());
                telemetry.addData("Y (left, in)", "%.2f", pose.y());
                telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
                telemetry.addData("forwardOdo raw ticks", forwardOdo.getCurrentPosition());
                telemetry.addData("strafeOdo raw ticks", strafeOdo.getCurrentPosition());
                telemetry.addLine("A resets pose to 0, 0, 0");
                telemetry.update();
                idle();
            }
        } finally {
            follower.stop();
        }
    }
}
