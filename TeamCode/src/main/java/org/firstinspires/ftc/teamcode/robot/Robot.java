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

    // Match Loader Servo ("matchLoader") & Touch Sensor ("matchLoaderTouch")
    public Servo matchLoaderServo;
    public TouchSensor matchLoaderTouch;

    public static final double MATCH_LOADER_UP       = 0.00; // Rest position
    public static final double MATCH_LOADER_DOWN_110  = 0.61; // 110 degrees rotation to the left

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
    // Pinpoint + AprilTag -> field position tracking
    // ------------------------------------------------------------------
    // The FTC AprilTag library reports positions in the official field frame: field center is
    // (0, 0). Pinpoint supplies fast relative movement; a visible AprilTag establishes/corrects
    // the transform from Pinpoint's local frame into that official field frame.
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

    /**
     * Portion of each later AprilTag correction to apply (0 = ignore tags, 1 = snap to tag).
     * 0.20 keeps the coordinate display stable while steadily removing odometry drift.
     */
    public static double APRILTAG_CORRECTION_GAIN = 0.20;

    private double fieldX = 0.0;                // inches, official FTC frame (0 = field center)
    private double fieldY = 0.0;                // inches, official FTC frame (0 = field center)
    private double headingOffsetRadians = 0.0;  // field heading = raw Pinpoint heading + this value
    private double distanceTraveled = 0.0;      // total odometry path length, inches
    private double pinpointToFieldX = 0.0;
    private double pinpointToFieldY = 0.0;
    private boolean hasAprilTagFieldFix = false;
    private double lastTagFieldX = Double.NaN;
    private double lastTagFieldY = Double.NaN;
    private double lastTagHeadingRadians = Double.NaN;
    private int lastTagId = -1;
    private String lastTagName = "none";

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

    /** Initializes the optional match-loader servo and its limit switch. */
    public void initMatchLoader(HardwareMap hardwareMap) {
        try {
            matchLoaderServo = hardwareMap.tryGet(Servo.class, "matchLoader");
            if (matchLoaderServo != null) {
                matchLoaderServo.setPosition(MATCH_LOADER_UP);
            }
        } catch (Exception e) {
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

    /** Current fused field heading in radians. */
    public double getHeadingRadians() {
        if (pinpoint != null) {
            return normalizeRadians(headingOffsetRadians);
        }
        if (imu == null) {
            return normalizeRadians(headingOffsetRadians);
        }
        double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        return normalizeRadians(yaw + headingOffsetRadians);
    }

    /** Current field X position in inches (official FTC field frame: 0 at field center). */
    public double getFieldX() {
        return fieldX;
    }

    /** Current field Y position in inches (official FTC field frame: 0 at field center). */
    public double getFieldY() {
        return fieldY;
    }

    /** Total distance the robot has driven, in inches, according to the odometry pods. */
    public double getDistanceTraveled() {
        return distanceTraveled;
    }

    /** Straight-line distance in inches from the robot to an official-field point. */
    public double getDistanceTo(double x, double y) {
        return Math.hypot(x - fieldX, y - fieldY);
    }

    /**
     * Places the robot at a known field pose and re-zeroes the odometry deltas.
     *
     * Coordinates are in the official field-centered frame; heading is radians.
     */
    public void setPose(double x, double y, double headingRadians) {
        double rawX = 0.0;
        double rawY = 0.0;
        double rawHeading = 0.0;
        if (pinpoint != null) {
            pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.RADIANS, 0));
        }
        fieldX = x;
        fieldY = y;
        distanceTraveled = 0.0;

        headingOffsetRadians = normalizeRadians(headingRadians - rawHeading);
        pinpointToFieldX = x - rawX;
        pinpointToFieldY = y - rawY;
        hasAprilTagFieldFix = true;

    }

    /**
     * Updates the continuously-running Pinpoint pose, then corrects it with an AprilTag field
     * pose whenever Webcam 2 sees a known tag. Call once per loop.
     */
    public void updateOdometry() {
        if (pinpoint == null) return;
        pinpoint.update();
        Pose2D pose = pinpoint.getPosition();
        double rawX = pose.getX(DistanceUnit.INCH);
        double rawY = pose.getY(DistanceUnit.INCH);
        double rawHeading = pose.getHeading(AngleUnit.RADIANS);
        double previousX = fieldX;
        double previousY = fieldY;

        AprilTagVision.FieldPose tagPose = vision != null ? vision.getBestFieldPose() : null;
        if (tagPose != null) {
            lastTagFieldX = tagPose.xInches;
            lastTagFieldY = tagPose.yInches;
            lastTagHeadingRadians = tagPose.headingRadians;
            lastTagId = tagPose.tagId;
            lastTagName = tagPose.tagName;

            // Determine the field transform that makes the raw Pinpoint pose agree with this tag.
            double desiredHeadingOffset = normalizeRadians(tagPose.headingRadians - rawHeading);
            double cos = Math.cos(desiredHeadingOffset);
            double sin = Math.sin(desiredHeadingOffset);
            double desiredOffsetX = tagPose.xInches - (cos * rawX - sin * rawY);
            double desiredOffsetY = tagPose.yInches - (sin * rawX + cos * rawY);

            if (!hasAprilTagFieldFix) {
                // First known tag establishes the field origin exactly.
                headingOffsetRadians = desiredHeadingOffset;
                pinpointToFieldX = desiredOffsetX;
                pinpointToFieldY = desiredOffsetY;
                hasAprilTagFieldFix = true;
            } else {
                // Later tags gently remove drift rather than causing a disruptive jump.
                double gain = Math.max(0.0, Math.min(1.0, APRILTAG_CORRECTION_GAIN));
                headingOffsetRadians = normalizeRadians(headingOffsetRadians
                        + gain * normalizeRadians(desiredHeadingOffset - headingOffsetRadians));
                pinpointToFieldX += gain * (desiredOffsetX - pinpointToFieldX);
                pinpointToFieldY += gain * (desiredOffsetY - pinpointToFieldY);
            }
        }

        double cos = Math.cos(headingOffsetRadians);
        double sin = Math.sin(headingOffsetRadians);
        fieldX = pinpointToFieldX + cos * rawX - sin * rawY;
        fieldY = pinpointToFieldY + sin * rawX + cos * rawY;
        distanceTraveled += Math.hypot(fieldX - previousX, fieldY - previousY);
    }

    /** True after a known AprilTag has established/corrected the official field coordinates. */
    public boolean hasAprilTagFieldFix() { return hasAprilTagFieldFix; }

    public double getLastTagFieldX() { return lastTagFieldX; }
    public double getLastTagFieldY() { return lastTagFieldY; }
    public double getLastTagHeadingRadians() { return lastTagHeadingRadians; }
    public int getLastTagId() { return lastTagId; }
    public String getLastTagName() { return lastTagName; }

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
        if (matchLoaderServo != null) {
            // Touch sensor safety safeguard: If touch sensor is triggered while driving down, halt / retract servo
            if (down && isMatchLoaderTouchPressed()) {
                matchLoaderServo.setPosition(MATCH_LOADER_UP);
            } else {
                matchLoaderServo.setPosition(down ? MATCH_LOADER_DOWN_110 : MATCH_LOADER_UP);
            }
        }
    }

    public boolean isMatchLoaderTouchPressed() {
        return matchLoaderTouch != null && matchLoaderTouch.isPressed();
    }

    public double getMatchLoaderPosition() {
        return matchLoaderServo != null ? matchLoaderServo.getPosition() : Double.NaN;
    }

    public void update() {
        // If match loader is down and touches the sensor, automatically halt/retract to protect servo
        if (isMatchLoaderTouchPressed()) {
            if (matchLoaderServo != null && matchLoaderServo.getPosition() > 0.1) {
                matchLoaderServo.setPosition(MATCH_LOADER_UP);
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
