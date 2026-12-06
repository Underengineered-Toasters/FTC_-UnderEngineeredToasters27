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
@Autonomous(name = "BlueAutonomousOne", group = "Autonomous")
public class BlueAutonomousOne extends LinearOpMode {

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;
    private IMU imu;

    // Hardware calibration (from your working test code)
    public static double WHEEL_DIAMETER_IN = 104.0 / 25.4; // 4.0945 in
    public static double TICKS_PER_REV     = 537.7;        // goBILDA 312 RPM Yellow Jacket
    public static double STRAFE_MULTIPLIER = 1.15;         // Mecanum rollers slip ~15% sideways; tune on field

    // Speed & timeout settings
    public static double DRIVE_SPEED = 0.45;
    public static double STRAFE_SPEED = 0.40;
    public static double MIN_SPEED = 0.15;

    // Proportional control gains
    public static double KP_DRIVE = 0.0025;
    public static double KP_HEADING = 0.025;
    public static double TOLERANCE_TICKS = 25;

    // Competition wait times (milliseconds)
    public static long START_WAIT_MS = 4500; // ~4.5s initial delay
    public static long INTAKE_WAIT_MS = 3000; // ~3.0s wait at flower intake

    // Field coordinates (Bottom-left = 0,0 | Blue Alliance = Right)
    // Start: (72, 124.5) -> Flower Intake: (135, 108) -> Blue Park: (135, 36)
    public static double LEG1_FORWARD_IN   = 63.0;  // 135 - 72
    public static double LEG1_STRAFE_R_IN  = 16.5;  // 124.5 - 108 (positive = strafe right)
    public static double LEG2_PARK_STRAFE_IN = 72.0; // 108 - 36 (positive = strafe right)

    @Override
    public void runOpMode() {
        frontLeft  = hardwareMap.get(DcMotor.class, "frontleft");
        frontRight = hardwareMap.get(DcMotor.class, "frontright");
        backLeft   = hardwareMap.get(DcMotor.class, "backleft");
        backRight  = hardwareMap.get(DcMotor.class, "backright");

        // Exact motor directions from your working test code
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

        telemetry.addData("Status", "BlueAutonomousOne Initialized");
        telemetry.addData("IMU Active", imu != null);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        if (imu != null) {
            imu.resetYaw();
        }

        // STEP 1: Wait ~4.5 seconds at start (72, 124.5)
        waitWithTelemetry("Waiting at Start", START_WAIT_MS);

        // STEP 2: Drive from (72, 124.5) to Flower Intake (135, 108)
        driveInches(LEG1_FORWARD_IN, DRIVE_SPEED, 4.0);
        strafeInches(LEG1_STRAFE_R_IN, STRAFE_SPEED, 3.0);

        // STEP 3: Wait ~3 seconds at Flower Intake (135, 108)
        // (Add intake motor/servo power here when ready)
        waitWithTelemetry("At Flower Intake", INTAKE_WAIT_MS);

        // STEP 4: Move from (135, 108) to Blue Park (135, 36)
        strafeInches(LEG2_PARK_STRAFE_IN, STRAFE_SPEED, 5.0);

        // Hold final telemetry until OpMode ends
        while (opModeIsActive()) {
            telemetry.addData("Status", "Blue Autonomous Complete - Parked");
            telemetry.addData("Final Heading", "%.1f deg", getHeadingDegrees());
            telemetry.update();
        }
    }

    /**
     * Drives straight forward (+) or backward (-) in inches while holding 0-degree IMU heading.
     */
    private void driveInches(double inches, double maxSpeed, double timeoutS) {
        double ticksPerInch = TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_IN);
        double targetTicks = inches * ticksPerInch;
        double direction = Math.signum(targetTicks);

        resetEncoders();
        setAllRunUsingEncoder();

        ElapsedTime timer = new ElapsedTime();
        timer.reset();

        while (opModeIsActive() && timer.seconds() < timeoutS) {
            double avgTicks = (
                    Math.abs(frontLeft.getCurrentPosition()) +
                            Math.abs(frontRight.getCurrentPosition()) +
                            Math.abs(backLeft.getCurrentPosition()) +
                            Math.abs(backRight.getCurrentPosition())
            ) / 4.0;

            double error = Math.abs(targetTicks) - avgTicks;
            if (error <= TOLERANCE_TICKS) break;

            double speed = Range.clip(error * KP_DRIVE, MIN_SPEED, Math.abs(maxSpeed)) * direction;
            double headingError = getHeadingDegrees();
            double turnCorrection = headingError * KP_HEADING;

            double leftPower  = Range.clip(speed + turnCorrection, -1.0, 1.0);
            double rightPower = Range.clip(speed - turnCorrection, -1.0, 1.0);

            frontLeft.setPower(leftPower);
            backLeft.setPower(leftPower);
            frontRight.setPower(rightPower);
            backRight.setPower(rightPower);

            telemetry.addData("Action", "Driving %.1f in", inches);
            telemetry.addData("Progress", "%.1f / %.1f in", avgTicks / ticksPerInch, Math.abs(inches));
            telemetry.addData("Heading", "%.1f deg", headingError);
            telemetry.update();
        }

        stopMotors();
    }

    /**
     * Strafes right (+) or left (-) in inches using Mecanum kinematics and IMU heading hold.
     */
    private void strafeInches(double inches, double maxSpeed, double timeoutS) {
        double ticksPerInch = (TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_IN)) * STRAFE_MULTIPLIER;
        double targetTicks = inches * ticksPerInch;
        double direction = Math.signum(targetTicks);

        resetEncoders();
        setAllRunUsingEncoder();

        ElapsedTime timer = new ElapsedTime();
        timer.reset();

        while (opModeIsActive() && timer.seconds() < timeoutS) {
            double avgTicks = (
                    Math.abs(frontLeft.getCurrentPosition()) +
                            Math.abs(frontRight.getCurrentPosition()) +
                            Math.abs(backLeft.getCurrentPosition()) +
                            Math.abs(backRight.getCurrentPosition())
            ) / 4.0;

            double error = Math.abs(targetTicks) - avgTicks;
            if (error <= TOLERANCE_TICKS) break;

            double strafeSpeed = Range.clip(error * KP_DRIVE, MIN_SPEED, Math.abs(maxSpeed)) * direction;
            double headingError = getHeadingDegrees();
            double turnCorrection = headingError * KP_HEADING;

            // Standard Mecanum strafe right (+): FL+, BL-, FR-, BR+
            double fl = Range.clip(strafeSpeed + turnCorrection, -1.0, 1.0);
            double bl = Range.clip(-strafeSpeed + turnCorrection, -1.0, 1.0);
            double fr = Range.clip(-strafeSpeed - turnCorrection, -1.0, 1.0);
            double br = Range.clip(strafeSpeed - turnCorrection, -1.0, 1.0);

            frontLeft.setPower(fl);
            backLeft.setPower(bl);
            frontRight.setPower(fr);
            backRight.setPower(br);

            telemetry.addData("Action", "Strafing %.1f in", inches);
            telemetry.addData("Progress", "%.1f / %.1f in", avgTicks / ticksPerInch, Math.abs(inches));
            telemetry.addData("Heading", "%.1f deg", headingError);
            telemetry.update();
        }

        stopMotors();
    }

    private void waitWithTelemetry(String label, long durationMs) {
        ElapsedTime waitTimer = new ElapsedTime();
        waitTimer.reset();
        while (opModeIsActive() && waitTimer.milliseconds() < durationMs) {
            telemetry.addData("Status", label);
            telemetry.addData("Remaining", "%.1f s", (durationMs - waitTimer.milliseconds()) / 1000.0);
            telemetry.update();
        }
    }

    private double getHeadingDegrees() {
        return imu != null ? imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES) : 0.0;
    }

    private void setAllRunUsingEncoder() {
        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    private void stopMotors() {
        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setPower(0);
        }
        sleep(100); // Brief settle pause between moves
    }

    private void resetEncoders() {
        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        }
        sleep(50);
    }
}