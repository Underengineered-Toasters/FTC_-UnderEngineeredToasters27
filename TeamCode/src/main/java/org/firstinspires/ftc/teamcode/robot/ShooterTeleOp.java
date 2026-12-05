package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.robot.subsystems.shooter1;
import org.firstinspires.ftc.teamcode.robot.subsystems.shooter2;

@TeleOp(name = "Drive + Shooter", group = "TeleOp")
@Disabled
public class ShooterTeleOp extends LinearOpMode {

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    // Two separate flywheel shooter instances
    private final shooter1 shooter1System = new shooter1(); // Motor Port 2 ("shooter1")
    private final shooter2 shooter2System = new shooter2(); // Motor Port 3 ("shooter2")

    @Override
    public void runOpMode() {

        frontLeft = hardwareMap.get(DcMotor.class, "frontleft");
        frontRight = hardwareMap.get(DcMotor.class, "frontright");
        backLeft = hardwareMap.get(DcMotor.class, "backleft");
        backRight = hardwareMap.get(DcMotor.class, "backright");

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.REVERSE);

        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // Initialize both shooter subsystems
        shooter1System.init(hardwareMap);
        shooter2System.init(hardwareMap);

        telemetry.addLine("Ready.");
        telemetry.addLine("Left Stick = Drive / Strafe");
        telemetry.addLine("Right Stick X = Turn");
        telemetry.addLine("Right Trigger = Run Shooter 1 & 2 FORWARD (100% Speed)");
        telemetry.addLine("Left Trigger  = Run Shooter 1 & 2 REVERSE (100% Speed)");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            double drive = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

            double frontLeftPower = drive + strafe + turn;
            double frontRightPower = drive - strafe - turn;
            double backLeftPower = drive - strafe + turn;
            double backRightPower = drive + strafe - turn;
            double denominator = Math.max(1.0, Math.max(
                    Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                    Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))));

            frontLeft.setPower(frontLeftPower / denominator);
            frontRight.setPower(frontRightPower / denominator);
            backLeft.setPower(backLeftPower / denominator);
            backRight.setPower(backRightPower / denominator);

            // Dual-Trigger Shooter Controls
            double rightTrigger = gamepad1.right_trigger;
            double leftTrigger  = gamepad1.left_trigger;

            if (rightTrigger > 0.05 || gamepad1.y || gamepad1.b || gamepad1.a) {
                // Right Trigger: Both motors spin FORWARD at 100% max speed
                shooter1System.spinForwardMaxSpeed();
                shooter2System.spinForwardMaxSpeed();

            } else if (leftTrigger > 0.05) {
                // Left Trigger: Both motors spin REVERSE at 100% max speed
                shooter1System.spinReverseMaxSpeed();
                shooter2System.spinReverseMaxSpeed();

            } else {
                // Stop both flywheel motors
                shooter1System.spinDown();
                shooter2System.spinDown();
            }

            telemetry.addData("Shooter 1 Power", "%.2f", shooter1System.getCurrentPower());
            telemetry.addData("Shooter 2 Power", "%.2f", shooter2System.getCurrentPower());
            telemetry.addData("Shooter 1 RPM", "%.0f RPM", shooter1System.getCurrentVelocityRPM());
            telemetry.addData("Shooter 2 RPM", "%.0f RPM", shooter2System.getCurrentVelocityRPM());
            telemetry.addData("Front motors", "L %.2f  R %.2f", frontLeftPower / denominator, frontRightPower / denominator);
            telemetry.addData("Back motors", "L %.2f  R %.2f", backLeftPower / denominator, backRightPower / denominator);

            telemetry.update();
        }

        shooter1System.spinDown();
        shooter2System.spinDown();
    }
}
