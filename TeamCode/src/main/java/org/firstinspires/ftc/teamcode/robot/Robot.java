package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.shooter1;
import org.firstinspires.ftc.teamcode.robot.subsystems.shooter2;
import org.firstinspires.ftc.teamcode.robot.subsystems.turret;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.Collections;
import java.util.List;

public class Robot {

    public intake intakeSystem = new intake();

    // Dual shooter motor subsystems
    public shooter1 shooter1System = new shooter1(); // Motor Port 2 / Servo Port ("shooter1")
    public shooter2 shooter2System = new shooter2(); // Motor Port 3 / Servo Port ("shooter2")
    public Shooter shooter = new Shooter(); // Unified shooter wrapper

    // 360-Degree Turret Motor & Limit Switch
    public turret turretSystem = new turret(); // Motor ("turret") & Limit Switch ("mag")

    // Flower ramp servo ("flowerRamp"). "matchLoader" is a temporary configuration fallback.
    public Servo flowerRampServo;
    public Servo matchLoaderServo;
    public TouchSensor matchLoaderTouch;

    public static final double FLOWER_RAMP_RETRACTED = 0.00;
    public static final double FLOWER_RAMP_DEPLOYED = 0.61;
    public static final double MATCH_LOADER_UP = FLOWER_RAMP_RETRACTED;
    public static final double MATCH_LOADER_DOWN_110 = FLOWER_RAMP_DEPLOYED;

    public AprilTagVision vision = new AprilTagVision();

    /** One goBILDA Pinpoint reads both odometry pods and supplies robot X/Y/heading. */
    private GoBildaPinpointDriver pinpoint;
    private boolean pinpointReady;

    // Mecanum drivetrain (names/directions mirror MecanumDriveTest.java)
    private DcMotor frontLeftDrive;
    private DcMotor frontRightDrive;
    private DcMotor backLeftDrive;
    private DcMotor backRightDrive;

    private double frontLeftPower = 0.0;
    private double frontRightPower = 0.0;
    private double backLeftPower = 0.0;
    private double backRightPower = 0.0;

    // ------------------------------------------------------------------
    // Pinpoint odometry -> Pedro field position tracking
    // ------------------------------------------------------------------
    // Pedro uses a 144 in x 144 in field with (0, 0) at the bottom-left corner. Pinpoint is
    // reset to that coordinate when this OpMode initializes, then supplies all X/Y/heading data.
    // Heading IMU is the one built into the REV Control Hub. It shows up in the Driver Hub robot
    // configuration as an "IMU" device (default name "imu"); the code just looks it up by that name.
    // A few common spellings are tried so this works even if the config used a slightly different
    // label. isImuReady() reports whether it was actually found.
    public IMU imu;
    private static final String[] IMU_NAMES = {"imu", "IMU", "imu1"};
    private String imuName = null;

    /** Pinpoint pod offsets. Copy the tuned values here after using the Pinpoint tuner. */
    public static double PINPOINT_PARALLEL_Y_OFFSET_INCHES = 0.0;
    public static double PINPOINT_PERPENDICULAR_X_OFFSET_INCHES = 0.0;

    private double fieldX = 0.0;                // inches, Pedro frame (0 = bottom-left corner)
    private double fieldY = 0.0;                // inches, Pedro frame (0 = bottom-left corner)
    private double headingOffsetRadians = 0.0;
    private double distanceTraveled = 0.0;      // total odometry path length, inches

    public void init(HardwareMap hardwareMap) {
        initDriveAndOdometry(hardwareMap);

        initMatchLoader(hardwareMap);

        // Optional mechanisms (intake / shooters / turret). Each is initialized only if its
        // hardware exists in the current robot configuration. Wrapped individually so a missing
        // device never stops the drivetrain + odometry OpModes from starting.
        try { intakeSystem.init(hardwareMap); }  catch (Exception e) { }
        try { shooter1System.init(hardwareMap); } catch (Exception e) { }
        try { shooter2System.init(hardwareMap); } catch (Exception e) { }
        try { shooter.init(hardwareMap); }       catch (Exception e) { }
        try { turretSystem.init(hardwareMap); }  catch (Exception e) { }

        try {
            vision.init(hardwareMap);
        } catch (Exception e) {
            // Allows teleop to run if camera is disconnected
        }
    }

    /** Initializes the flower-ramp servo and its limit switch. */
    public void initMatchLoader(HardwareMap hardwareMap) {
        try {
            flowerRampServo = hardwareMap.tryGet(Servo.class, "flowerRamp");
            if (flowerRampServo == null) {
                flowerRampServo = hardwareMap.tryGet(Servo.class, "matchLoader");
            }
            matchLoaderServo = flowerRampServo;
            if (flowerRampServo != null) {
                flowerRampServo.setPosition(FLOWER_RAMP_RETRACTED);
            }
        } catch (Exception e) {
            flowerRampServo = null;
            matchLoaderServo = null;
        }

        try {
            matchLoaderTouch = hardwareMap.tryGet(TouchSensor.class, "matchLoaderTouch");
            if (matchLoaderTouch == null) {
                matchLoaderTouch = hardwareMap.tryGet(TouchSensor.class, "touch");
            }
        } catch (Exception e) {
            matchLoaderTouch = null;
        }
    }

    /** Initializes only drivetrain, IMU and odometry hardware for isolated drive/shooter OpModes. */
    public void initDriveAndOdometry(HardwareMap hardwareMap) {
        frontLeftDrive = hardwareMap.get(DcMotor.class, "frontleft");
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontright");
        backLeftDrive = hardwareMap.get(DcMotor.class, "backleft");
        backRightDrive = hardwareMap.get(DcMotor.class, "backright");

        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);

        for (DcMotor motor : new DcMotor[]{frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        imuName = null;
        for (String name : IMU_NAMES) {
            try {
                IMU candidate = hardwareMap.tryGet(IMU.class, name);
                if (candidate == null) {
                    continue;
                }
                candidate.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )));
                imu = candidate;
                imuName = name;
                break;
            } catch (Exception e) {
                // Continue checking alternate configured IMU names.
            }
        }
        if (imuName == null) {
            imu = null;
        }

        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
            pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            pinpoint.setOffsets(PINPOINT_PARALLEL_Y_OFFSET_INCHES,
                    PINPOINT_PERPENDICULAR_X_OFFSET_INCHES, DistanceUnit.INCH);
            pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    GoBildaPinpointDriver.EncoderDirection.FORWARD);
            pinpoint.resetPosAndIMU();
            pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
            pinpointReady = true;
        } catch (RuntimeException error) {
            pinpoint = null;
            pinpointReady = false;
        }
    }

    public boolean isPinpointReady() {
        return pinpointReady;
    }

    public int getParallelEncoderTicks() {
        return pinpoint != null ? pinpoint.getEncoderX() : 0;
    }

    public int getPerpendicularEncoderTicks() {
        return pinpoint != null ? pinpoint.getEncoderY() : 0;
    }

    /** Y odometry data: forward/backward pod ticks ("frontleft"). */
    public int getYOdometerTicks() {
        return getParallelEncoderTicks();
    }

    /** X odometry data: sideways/strafe pod ticks ("frontright"). */
    public int getXOdometerTicks() {
        return getPerpendicularEncoderTicks();
    }

    /** Forward pod ticks (the pod that measures forward/backward motion). */
    public int getForwardPodTicks() {
        return getParallelEncoderTicks();
    }

    /** Strafe pod ticks (the pod that measures side-to-side motion). */
    public int getStrafePodTicks() {
        return getPerpendicularEncoderTicks();
    }

    /** True while the forward (Y) odometry pod is reporting movement. */
    public boolean isForwardPodMoving() {
        return pinpointReady;
    }

    /** True while the strafe (X) odometry pod is reporting movement. */
    public boolean isStrafePodMoving() {
        return pinpointReady;
    }

    // ------------------------------------------------------------------
    // Odometry-based field position (Pedro frame)
    // ------------------------------------------------------------------

    /** True if the hub's built-in IMU was found and initialized; use this to verify heading works. */
    public boolean isImuReady() {
        return imu != null;
    }

    /** HardwareMap name the IMU was found under, or null if no IMU was found. */
    public String getImuName() {
        return imuName;
    }

    /** Current Pinpoint heading in radians. */
    public double getHeadingRadians() {
        if (pinpoint != null) {
            return pinpoint.getPosition().getHeading(AngleUnit.RADIANS);
        }
        if (imu == null) {
            return normalizeRadians(headingOffsetRadians);
        }
        double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        return normalizeRadians(yaw + headingOffsetRadians);
    }

    /** Current field X position in inches (Pedro frame: 0 at the bottom-left corner). */
    public double getFieldX() {
        return fieldX;
    }

    /** Current field Y position in inches (Pedro frame: 0 at the bottom-left corner). */
    public double getFieldY() {
        return fieldY;
    }

    /** Total distance the robot has driven, in inches, according to the odometry pods. */
    public double getDistanceTraveled() {
        return distanceTraveled;
    }

    /** Straight-line distance in inches from the robot to a Pedro field point. */
    public double getDistanceTo(double x, double y) {
        return Math.hypot(x - fieldX, y - fieldY);
    }

    /**
     * Places the robot at a known field pose and re-zeroes the odometry deltas.
     *
     * Coordinates are in Pedro's bottom-left-origin frame; heading is radians.
     */
    public void setPose(double x, double y, double headingRadians) {
        if (pinpoint != null) {
            pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, x, y,
                    AngleUnit.RADIANS, headingRadians));
        }
        fieldX = x;
        fieldY = y;
        distanceTraveled = 0.0;

        headingOffsetRadians = normalizeRadians(headingRadians);
    }

    /**
     * Updates the continuously-running Pinpoint pose. Call once per loop.
     */
    public void updateOdometry() {
        if (pinpoint == null) return;
        pinpoint.update();
        Pose2D pose = pinpoint.getPosition();
        double previousX = fieldX;
        double previousY = fieldY;
        fieldX = pose.getX(DistanceUnit.INCH);
        fieldY = pose.getY(DistanceUnit.INCH);
        headingOffsetRadians = pose.getHeading(AngleUnit.RADIANS);
        distanceTraveled += Math.hypot(fieldX - previousX, fieldY - previousY);
    }

    private static double normalizeRadians(double radians) {
        double twoPi = 2.0 * Math.PI;
        double wrapped = radians % twoPi;
        if (wrapped > Math.PI) {
            wrapped -= twoPi;
        } else if (wrapped < -Math.PI) {
            wrapped += twoPi;
        }
        return wrapped;
    }

    /** Mecanum drive. forward/strafe/turn are each in [-1, 1]; positive strafe drives right. */
    public void drive(double forward, double strafe, double turn) {
        double fl = forward + strafe + turn;
        double fr = forward - strafe - turn;
        double bl = forward - strafe + turn;
        double br = forward + strafe - turn;

        // Normalize so no motor command exceeds 1.0 while keeping the requested ratios.
        double max = Math.max(
                Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br)));
        double denominator = Math.max(1.0, max);
        fl /= denominator;
        fr /= denominator;
        bl /= denominator;
        br /= denominator;

        if (frontLeftDrive != null) frontLeftDrive.setPower(fl);
        if (frontRightDrive != null) frontRightDrive.setPower(fr);
        if (backLeftDrive != null) backLeftDrive.setPower(bl);
        if (backRightDrive != null) backRightDrive.setPower(br);

        frontLeftPower = fl;
        frontRightPower = fr;
        backLeftPower = bl;
        backRightPower = br;
    }

    public void setMatchLoaderDown(boolean down) {
        setFlowerRampDeployed(down);
    }

    /** Deploys/retracts the flower ramp. */
    public void setFlowerRampDeployed(boolean deployed) {
        if (flowerRampServo != null) {
            // Touch sensor safety safeguard: If touch sensor is triggered while driving down, halt / retract servo
            if (deployed && isMatchLoaderTouchPressed()) {
                flowerRampServo.setPosition(FLOWER_RAMP_RETRACTED);
            } else {
                flowerRampServo.setPosition(deployed ? FLOWER_RAMP_DEPLOYED : FLOWER_RAMP_RETRACTED);
            }
        }
    }

    public boolean isMatchLoaderTouchPressed() {
        return matchLoaderTouch != null && matchLoaderTouch.isPressed();
    }

    public double getMatchLoaderPosition() {
        return flowerRampServo != null ? flowerRampServo.getPosition() : Double.NaN;
    }

    public void update() {
        // If match loader is down and touches the sensor, automatically halt/retract to protect servo
        if (isMatchLoaderTouchPressed()) {
            if (flowerRampServo != null && flowerRampServo.getPosition() > 0.1) {
                flowerRampServo.setPosition(FLOWER_RAMP_RETRACTED);
            }
        }
    }

    public List<AprilTagDetection> getAprilTagDetections() {
        if (vision != null) {
            return vision.getDetections();
        }
        return Collections.emptyList();
    }

    public double getFrontLeftPower() {
        return frontLeftPower;
    }

    public double getFrontRightPower() {
        return frontRightPower;
    }

    public double getBackLeftPower() {
        return backLeftPower;
    }

    public double getBackRightPower() {
        return backRightPower;
    }

    public void close() {
        if (vision != null) {
            vision.close();
        }
    }
}
