package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Config
@Autonomous(name = "AutonHardcodeTEST", group = "Autonomous")
public class AutonomousHardcode extends LinearOpMode {

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;
    private IMU imu;


    // 104mm goBILDA GripForce Mecanum Wheel Calibration
    public static volatile double  WHEEL_DIAMETER_IN = 104.0 / 25.4; // 4.0945 in
    public static volatile double TICKS_PER_REV     = 537.7;        // goBILDA 312 RPM Yellow Jacket
    public static volatile double TARGET_INCHES     = 24.0;
    public static volatile double DRIVE_SPEED       = 0.25;
    public static volatile double TIMEOUT_SECONDS  = 1.0;

    // Tuning constants for straight driving & smooth stop
    public static double KP_DRIVE = 0.0025; // Slowdown gain as it approaches target
    public static double KP_HEADING = 0.02;   // Straight-line IMU correction gain
    public static double MIN_SPEED = 0.15;   // Minimum power to overcome friction
    public static double TOLERANCE_TICKS = 30;     // Acceptable error (~0.70 inches)

    @Override
    public void runOpMode() {
        frontLeft  = hardwareMap.get(DcMotor.class, "frontleft");
        frontRight = hardwareMap.get(DcMotor.class, "frontright");
        backLeft   = hardwareMap.get(DcMotor.class, "backleft");
        backRight  = hardwareMap.get(DcMotor.class, "backright");

        // Standard Mecanum setup: left side reversed
        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        try {
            imu = hardwareMap.get(IMU.class, "imu");
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
            )));
        } catch (Exception e) {
            imu = null;
        }

        resetEncoders();

        double ticksPerInch = TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_IN);
        telemetry.addData("Status", "Initialized - Ready for 24 in drive");
        telemetry.addData("Ticks Per Inch", "%.2f", ticksPerInch);
        telemetry.addData("IMU Active", imu != null);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        if (imu != null) {
            imu.resetYaw();
        }

        driveInches(TARGET_INCHES, DRIVE_SPEED, TIMEOUT_SECONDS);

        // Hold final telemetry on screen until OpMode stops
        while (opModeIsActive()) {
            telemetry.addData("Status", "24 Inch Move Complete");
            telemetry.addData("Final Heading", "%.1f deg", getHeadingDegrees());
            telemetry.addData("FL / FR Ticks", "%d / %d", frontLeft.getCurrentPosition(), frontRight.getCurrentPosition());
            telemetry.addData("BL / BR Ticks", "%d / %d", backLeft.getCurrentPosition(), backRight.getCurrentPosition());
            telemetry.update();
        }
    }

    private void driveInches(double inches, double maxSpeed, double timeoutS) {
        double ticksPerInch = TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_IN);
        double targetTicks = inches * ticksPerInch;
        double direction = Math.signum(targetTicks);

        resetEncoders();

        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        ElapsedTime timer = new ElapsedTime();
        timer.reset();

        while (opModeIsActive() && timer.seconds() < timeoutS) {
            // Use absolute values so a single reversed encoder wire won't cancel out the average
            double avgTicks = (
                    Math.abs(frontLeft.getCurrentPosition()) +
                            Math.abs(frontRight.getCurrentPosition()) +
                            Math.abs(backLeft.getCurrentPosition()) +
                            Math.abs(backRight.getCurrentPosition())
            ) / 4.0;

            double error = Math.abs(targetTicks) - avgTicks;

            // Stop once within target tolerance
            if (error <= TOLERANCE_TICKS) {
                break;
            }

            // Proportional speed control with minimum power floor
            double speed = Range.clip(error * KP_DRIVE, MIN_SPEED, Math.abs(maxSpeed)) * direction;

            // Keep robot driving straight using IMU yaw (0 degrees target)
            double headingError = getHeadingDegrees();
            double turnCorrection = headingError * KP_HEADING;

            double leftPower  = Range.clip(speed + turnCorrection, -1.0, 1.0);
            double rightPower = Range.clip(speed - turnCorrection, -1.0, 1.0);

            frontLeft.setPower(leftPower);
            backLeft.setPower(leftPower);
            frontRight.setPower(rightPower);
            backRight.setPower(rightPower);

            telemetry.addData("Progress", "%.1f / %.1f in", avgTicks / ticksPerInch, inches);
            telemetry.addData("Heading", "%.1f deg", headingError);
            telemetry.addData("FL / FR", "%d / %d", frontLeft.getCurrentPosition(), frontRight.getCurrentPosition());
            telemetry.addData("BL / BR", "%d / %d", backLeft.getCurrentPosition(), backRight.getCurrentPosition());
            telemetry.update();
        }

        // Stop all motors cleanly
        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setPower(0);
        }
    }

    private double getHeadingDegrees() {
        return imu != null ? imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES) : 0.0;
    }

    private void resetEncoders() {
        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        }
        // Small pause to let the REV Hub finish resetting over the bus
        sleep(50);
    }
}