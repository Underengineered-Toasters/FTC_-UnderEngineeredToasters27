package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Hardware and calibrated Pedro Pathing configuration for the competition robot. */
public final class Constants {
    private Constants() { }

    /** Safety switch for generated autonomous paths. Set true only after confirming localization. */
    public static final boolean AUTONOMOUS_ARMED = true;

    // Pedro autonomous only. Disabling the shooter or intake prevents shot feeding.
    public static final boolean ENABLE_SHOOTER = false;
    public static final boolean ENABLE_INTAKE = false;
    public static final boolean ENABLE_TURRET = true;

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontleft");
        c.frontRightName.set("frontright");
        c.backLeftName.set("backleft");
        c.backRightName.set("backright");
        c.powerThreshold.set(0.0);
        // Must match Robot.initDriveAndOdometry() for the corrected Control Hub configuration.
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);
    });

    // goBILDA Pinpoint: both pods plug into the Pinpoint, which supplies X, Y and heading (own IMU).
    // Offsets use goBILDA's convention (inches, measured from the robot's center of rotation):
    //   xPodOffset = sideways distance of the FORWARD-measuring pod; LEFT of center is positive.
    //   yPodOffset = forward distance of the STRAFE-measuring pod; FORWARD of center is positive.
    // TODO: confirm signs on the robot (spin-in-place test in OdometryCalibrationDrive).
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.xPodOffset.set(-2.2475);
        c.yPodOffset.set(-6.0830);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryForward = Controller.proportional(0.3);
        Controller secondaryForward = Controller.proportional(0.1);
        Controller primaryStrafe = Controller.proportional(0.3);
        Controller secondaryStrafe = Controller.proportional(0.1);

        c.forwardTranslational.set(Controller.piecewise(secondaryForward).put(2.5, primaryForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryStrafe).put(2.5, primaryStrafe));
        c.coast.set(Controller.proportionalFeedforward(0.010978350889324107));
        c.brake.set(Controller.proportionalFeedforward(0.008731598255925491));
        c.headingFeedback.set(Controller.proportional(2.5));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05642143125655298, 0.0063829525363003695));
        c.linearBrakeCoefficients.set(Matrix.diag(0.10605894992901523, 0.08719146175596092));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014663966976606565, 0.0013837064502458813));
        c.maxAchievableForwardVelocity.set(66.88);
        c.maxAchievableStrafeVelocity.set(66.88);
        c.naturalForwardDeceleration.set(85.01144677379789);
        c.naturalStrafeDeceleration.set(104.49787535782846);
        c.maxAccelerationConstraint.set(66.88);
        c.maxDecelerationConstraint.set(66.88);
        c.headingConstraint.set(3.4);
    });

    public static final String FRONTLEFT = "frontleft";
    public static final String FRONTRIGHT = "frontright";
    public static final String BACKLEFT = "backleft";
    public static final String BACKRIGHT = "backright";
    /** Drive motor names, in Pedro's FL, FR, BL, BR order. */
    public static final String[] DRIVE_MOTOR_NAMES = {FRONTLEFT, FRONTRIGHT, BACKLEFT, BACKRIGHT};

    public static Follower create(HardwareMap hardwareMap) {
        // Pedro never sets the run mode, and a motor keeps the mode its last OpMode left it in.
        // Pedro drives with raw power, so force open-loop: in RUN_USING_ENCODER, power 0 makes
        // the hub's velocity loop actively hold zero speed, which can buzz and draw current.
        for (String name : DRIVE_MOTOR_NAMES) {
            hardwareMap.get(DcMotor.class, name).setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
