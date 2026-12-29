package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/** Drive-only parking estimate; leaves the existing Basic Out and Back Auto intact. */
public abstract class BasicParkingAutonomous extends LinearOpMode {
    // Starting estimates from BasicAutonomous, not measured parking coordinates.
    public static final double FIRST_FORWARD_INCHES = 7.0;
    public static final double SECOND_FORWARD_INCHES = 46.0;
    public static final double THIRD_FORWARD_INCHES = 7.0;
    public static final double FOURTH_FORWARD_INCHES = 46.0;
    public static final double BACKWARD_INCHES = 7.0;
    private static final double INCHES_PER_SECOND_AT_HALF_POWER = 20.0;
    private static final double TURN_POWER = 0.565;
    private static final double SECONDS_PER_90_DEGREES = 0.60;

    private DcMotor frontLeftDrive;
    private DcMotor frontRightDrive;
    private DcMotor backLeftDrive;
    private DcMotor backRightDrive;

    @Override public void runOpMode() {
        try {
            // Do not initialize Robot: it also initializes shooters, intake, camera and loader.
            frontLeftDrive = hardwareMap.get(DcMotor.class, "frontleft");
            frontRightDrive = hardwareMap.get(DcMotor.class, "frontright");
            backLeftDrive = hardwareMap.get(DcMotor.class, "backleft");
            backRightDrive = hardwareMap.get(DcMotor.class, "backright");

            // Match the configured mecanum directions.
            frontLeftDrive.setDirection(DcMotor.Direction.FORWARD);
            frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
            backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
            backRightDrive.setDirection(DcMotor.Direction.REVERSE);

            for (DcMotor motor : driveMotors()) {
                motor.setPower(0);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }

            telemetry.addLine("Basic Autonomous - drive only, estimated distances");
            telemetry.addLine("Forward 7, right 90, forward 46, left 90");
            telemetry.addLine("Forward 7, left 90, forward 46, left 90, back 7");
            telemetry.addLine("No shooter, intake, loader or camera actions");
            telemetry.update();
            waitForStart();
            if (!opModeIsActive()) return;

            // Execute the selected child OpMode's forward or strafe movement.
            drive();

            if (opModeIsActive()) {
                telemetry.addLine("Parking route complete");
                telemetry.update();
            }
        } finally {
            stopDrive();
        }
    }

    public abstract void drive();

    private DcMotor[] driveMotors() {
        return new DcMotor[]{frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive};
    }

    protected void driveInches(double inches, double power) {
        double seconds = Math.abs(inches) / (INCHES_PER_SECOND_AT_HALF_POWER * (power / 0.5));
        driveFor(Math.copySign(power, inches), 0, 0, seconds);
    }

    /** Positive strafe is robot-right; negative strafe is robot-left. */
    protected void strafeInches(double inches, double power) {
        double seconds = Math.abs(inches) / (INCHES_PER_SECOND_AT_HALF_POWER * (power / 0.5));
        driveFor(0, Math.copySign(power, inches), 0, seconds);
    }

    private void turn90(boolean rightTurn) {
        driveFor(0, 0, rightTurn ? TURN_POWER : -TURN_POWER, SECONDS_PER_90_DEGREES);
    }

    /** Mecanum mix: forward, strafe, and turn are each in [-1, 1]. */
    private void driveFor(double forward, double strafe, double turn, double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            double fl = forward + strafe + turn;
            double fr = forward - strafe - turn;
            double bl = forward - strafe + turn;
            double br = forward + strafe - turn;
            double scale = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                    Math.max(Math.abs(bl), Math.abs(br))));

            frontLeftDrive.setPower(fl / scale);
            frontRightDrive.setPower(fr / scale);
            backLeftDrive.setPower(bl / scale);
            backRightDrive.setPower(br / scale);
            telemetry.addData("Forward / strafe / turn", "%.2f / %.2f / %.2f", forward, strafe, turn);
            telemetry.addData("Step time", "%.2f / %.2f seconds", timer.seconds(), seconds);
            telemetry.update();
            idle();
        }
        stopDrive();
    }

    private void stopDrive() {
        if (frontLeftDrive != null) frontLeftDrive.setPower(0);
        if (frontRightDrive != null) frontRightDrive.setPower(0);
        if (backLeftDrive != null) backLeftDrive.setPower(0);
        if (backRightDrive != null) backRightDrive.setPower(0);
    }
}
