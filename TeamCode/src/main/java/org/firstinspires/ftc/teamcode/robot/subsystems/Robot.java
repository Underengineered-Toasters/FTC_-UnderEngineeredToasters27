package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.teleops.AprilTagVision;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.Collections;
import java.util.List;

@Config
public class Robot {

    public Intake intakeSystem = new Intake();
    public Loader loaderSystem = new Loader();

    // Dual shooter motor subsystems

    public ShooterSubsystem shooter;
    public EncoderDualShooterSubsystem dualShooter;

    // 360-Degree Turret Motor & Limit Switch
    public Turret turretSystem = new Turret(); // Motor ("turret") & Limit Switch ("mag")

    // Flower ramp servo configured as "flowerRamp".
    public Servo flowerRampServo1;
    public CRServo sideRoller;
    public CRServo sideRoller2;
    public static volatile double SIDE_ROLLER_POWER = 1.0;

    public TouchSensor flowerTouchSensor;
    // Servo position is normalized from 0.0 to 1.0 across approximately 180 degrees.
    // The new rest position is 90 degrees from the old 0.00 position. Deploying moves
    // another 90 degrees, and retracting returns exactly to the new rest position.
    public static volatile double FLOWER_RAMP_RETRACTED = 0.0;
    public static volatile double FLOWER_RAMP_DEPLOYED = 0.21;
    public static final double MATCH_LOADER_DOWN_110 = FLOWER_RAMP_DEPLOYED;

    public AprilTagVision vision = new AprilTagVision();

    // Mecanum drivetrain (names/directions mirror MecanumDriveTest.java)
    private DcMotor frontLeftDrive;
    private DcMotor frontRightDrive;
    private DcMotor backLeftDrive;
    private DcMotor backRightDrive;

    private double leftPower = 0.0;
    private double rightPower = 0.0;
    public static volatile boolean USE_FOLLOWER = false;

    // ------------------------------------------------------------------
    // Odometry -> field position tracking
    // ------------------------------------------------------------------
    // Pedro Pathing uses a right-hand field frame whose origin (0,0) is the BOTTOM-LEFT corner of
    // the 144" x 144" field. +x points to the robot's right, +y points up the field, and heading is
    // counterclockwise with 0 rad = facing +x. We integrate the odometry pods in that same frame so
    // this code reports X/Y position and distance traveled in the coordinates Pedro's paths use.
    // Heading IMU is the one built into the REV Control Hub. It shows up in the Driver Hub robot
    // configuration as an "IMU" device (default name "imu"); the code just looks it up by that name.
    // A few common spellings are tried so this works even if the config used a slightly different
    // label. isImuReady() reports whether it was actually found.
    public IMU imu;
    private static final String[] IMU_NAMES = {"imu", "IMU", "imu1"};
    private String imuName = null;

    // Measured by the team's Pedro Two Wheel AutoTune procedure.
    public static final double FORWARD_TICKS_TO_INCHES = 0.0016335172015208453;
    public static final double STRAFE_TICKS_TO_INCHES  = 0.0018013083543485444;

    /** Pinpoint odometry; null until initOdometry() finds the device. */
    private PinpointLocalizer odometry;

    private double fieldX = 0.0;                // inches, Pedro frame (0 = left edge of the field)
    private double fieldY = 0.0;                // inches, Pedro frame (0 = bottom edge of the field)
    private double headingOffsetRadians = 0.0;  // aligns raw IMU yaw with a chosen field heading
    private double distanceTraveled = 0.0;      // total odometry path length, inches

    private int previousForwardTicks = 0;
    private int previousStrafeTicks = 0;

    // Pod motion indicators. A pod counts as "in motion" while its ticks keep changing, and stays
    // "in motion" for a short grace period afterwards so the Driver Station telemetry is readable
    // instead of flickering on and off every loop.
    public static final double ODOM_MOTION_THRESHOLD_INCHES = 0.001; // smallest change that counts as movement
    public static final long ODOM_MOTION_TIMEOUT_MS = 250;           // how long "in motion" lingers

    private boolean forwardPodMoving = false;
    private boolean strafePodMoving = false;
    private long lastForwardMoveMs = 0;
    private long lastStrafeMoveMs = 0;
    private Follower follower;
    private Telemetry telemetry;
    public Robot() {
    }

    public void init(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        follower = Constants.create(hardwareMap);
        follower.setPose(Pose.zero());
        initDriveAndOdometry(hardwareMap);

        initMatchLoader(hardwareMap);
        sideRoller = hardwareMap.tryGet(CRServo.class, "sideRoller");
        sideRoller2 = hardwareMap.tryGet(CRServo.class, "sideRoller2");
        if (sideRoller != null) sideRoller.setPower(0.0);
        if (sideRoller2 != null) sideRoller2.setPower(0.0);

        // Optional mechanisms (intake / shooters / turret). Each is initialized only if its
        // hardware exists in the current robot configuration. Wrapped individually so a missing
        // device never stops the drivetrain + odometry OpModes from starting.
        dualShooter = EncoderDualShooterSubsystem.tryCreate(hardwareMap, false);
        shooter = dualShooter == null ? ShooterSubsystem.tryCreateServoShooter(hardwareMap) : null;
        try { intakeSystem.init(hardwareMap); }  catch (Exception e) { }
        try { loaderSystem.init(hardwareMap, telemetry); } catch (Exception e) {
            telemetry.addData("Loader issue:", e.getMessage());
        }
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
            flowerRampServo1 = hardwareMap.tryGet(Servo.class, "flowerRamp");
            if (flowerRampServo1 != null) {
                setFlowerRampDeployed(false);
            }
        } catch (Exception e) {
            flowerRampServo1 = null;
        }

        try {
            flowerTouchSensor = hardwareMap.tryGet(TouchSensor.class, "matchLoaderTouch");
            if (flowerTouchSensor == null) {
                flowerTouchSensor = hardwareMap.tryGet(TouchSensor.class, "touch");
            }
        } catch (Exception e) {
            flowerTouchSensor = null;
        }
    }

    /** Initializes only drivetrain, IMU and odometry hardware for isolated drive/shooter OpModes. */
    public void initDriveAndOdometry(HardwareMap hardwareMap) {
        frontLeftDrive = hardwareMap.get(DcMotor.class, Constants.FRONTLEFT);
        frontRightDrive = hardwareMap.get(DcMotor.class, Constants.FRONTRIGHT);
        backLeftDrive = hardwareMap.get(DcMotor.class, Constants.BACKLEFT);
        backRightDrive = hardwareMap.get(DcMotor.class, Constants.BACKRIGHT);

        // Directions for the corrected Control Hub configuration, where each name is the
        // physical wheel it drives. Keep in sync with pedro/Constants.java.
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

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

    }

    /**
     * Starts Pinpoint odometry at (0, 0, 0). Keep the robot still: this recalibrates its IMU.
     * Opt-in, so OpModes that create their own Pedro Follower do not open the Pinpoint twice.
     */
    public void initOdometry(HardwareMap hardwareMap) {
        try {
            odometry = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        } catch (RuntimeException e) {
            odometry = null; // Driving still works without the Pinpoint.
        }
        setPose(0, 0, 0);
    }

    public boolean isOdometryReady() {
        return odometry != null;
    }

    /** True while the forward (Y) odometry pod is reporting movement. */
    public boolean isForwardPodMoving() {
        return forwardPodMoving;
    }

    /** True while the strafe (X) odometry pod is reporting movement. */
    public boolean isStrafePodMoving() {
        return strafePodMoving;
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

    /** Current heading in radians, Pedro convention (0 = facing +x, counterclockwise positive). */
    public double getHeadingRadians() {
        if (odometry != null) {
            return normalizeRadians(odometry.state().pose().heading());
        }
        if (imu == null) {
            return normalizeRadians(headingOffsetRadians);
        }
        double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        return normalizeRadians(yaw + headingOffsetRadians);
    }

    /** Current field X position in inches (Pedro frame: 0 at the left edge of the field). */
    public double getFieldX() {
        return fieldX;
    }

    /** Current field Y position in inches (Pedro frame: 0 at the bottom edge of the field). */
    public double getFieldY() {
        return fieldY;
    }

    /** Total distance the robot has driven, in inches, according to the odometry pods. */
    public double getDistanceTraveled() {
        return distanceTraveled;
    }

    /** Straight-line distance in inches from the robot to a field point (Pedro frame). */
    public double getDistanceTo(double x, double y) {
        return Math.hypot(x - fieldX, y - fieldY);
    }

    /**
     * Places the robot at a known field pose and re-zeroes the odometry deltas.
     *
     * Call this at the start of autonomous with the robot's real starting coordinates so the
     * tracked position lines up with Pedro's corner-origin frame (and, if desired, matches the
     * pose you pass to follower.setPose(...)). Coordinates are inches; heading is radians.
     */
    public void setPose(double x, double y, double headingRadians) {
        fieldX = x;
        fieldY = y;
        distanceTraveled = 0.0;
        if (odometry != null) {
            odometry.setPose(new Pose(x, y, headingRadians));
        }

        if (imu != null) {
            double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            headingOffsetRadians = normalizeRadians(headingRadians - yaw);
        } else {
            headingOffsetRadians = normalizeRadians(headingRadians);
        }

    }

    /** Zeroes odometry X and Y where the robot stands now, keeping its heading. */
    public void resetOdometryXY() {
        setPose(0, 0, getHeadingRadians());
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

    /** Tank-style convenience (no strafe). Kept so existing OpModes compile unchanged. */
    public void drive(double forward, double turn) {
        drive(forward, 0.0, turn);
    }

    /** Mecanum drive. Inputs are field-relative; positive strafe drives toward field +Y. */
    public void drive(double forward, double strafe, double turn) {
        double heading = USE_FOLLOWER && follower != null
                ? follower.pose().heading()
                : getHeadingRadians();
        DrivePowers robotPowers = ManualDrive.fieldCentric(forward, strafe, turn, -heading);

        telemetry.addData("Drive mode", USE_FOLLOWER ? "Pedro follower" : "direct mecanum");
        telemetry.addData("Heading", "%.2f", heading);
        telemetry.addData("Field forward", "%.2f", forward);
        telemetry.addData("Field strafe", "%.2f", strafe);
        telemetry.addData("Field turn", "%.2f", turn);

        if (USE_FOLLOWER && follower != null) {
            follower.manual(robotPowers);
            follower.update();
            return;
        }

        double fl = robotPowers.forward() + robotPowers.strafe() + robotPowers.turn();
        double fr = robotPowers.forward() - robotPowers.strafe() - robotPowers.turn();
        double bl = robotPowers.forward() - robotPowers.strafe() + robotPowers.turn();
        double br = robotPowers.forward() + robotPowers.strafe() - robotPowers.turn();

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

        leftPower = (fl + bl) / 2.0;
        rightPower = (fr + br) / 2.0;
    }

    public void setSideRollerPower(double power) {
        double clipped = Math.max(-1.0, Math.min(1.0, power));
        if (sideRoller != null) sideRoller.setPower(clipped);
        if (sideRoller2 != null) sideRoller2.setPower(clipped);
    }

    public void setMatchLoaderDown(boolean down) {
        setFlowerRampDeployed(down);
    }

    /** Deploys/retracts the flower ramp. */
    public void setFlowerRampDeployed(boolean deployed) {
        if (flowerRampServo1 != null) {
            flowerRampServo1.setPosition(deployed ? FLOWER_RAMP_DEPLOYED : FLOWER_RAMP_RETRACTED);
        }
    }

    public boolean isMatchLoaderTouchPressed() {
        return flowerTouchSensor != null && flowerTouchSensor.isPressed();
    }

    public double getMatchLoaderPosition() {
        return flowerRampServo1 != null ? flowerRampServo1.getPosition() : Double.NaN;
    }


    /** Call once per loop. Refreshes the field position when Pinpoint odometry is running. */
    public void update() {
        if (odometry == null) return;
        odometry.update();
        Pose pose = odometry.state().pose();
        distanceTraveled += Math.hypot(pose.x() - fieldX, pose.y() - fieldY);
        fieldX = pose.x();
        fieldY = pose.y();
    }

    public List<AprilTagDetection> getAprilTagDetections() {
        if (vision != null) {
            return vision.getDetections();
        }
        return Collections.emptyList();
    }

    public double getLeftPower() {
        return leftPower;
    }

    public double getRightPower() {
        return rightPower;
    }

    public void close() {
        if (vision != null) {
            vision.close();
        }
    }
}
