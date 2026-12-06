package org.firstinspires.ftc.teamcode.robot.teleops;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Robot;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

/**
 * Basic Autonomous OpMode for FTC testing.
 * shoots ball blindly, go to flower, then park
 */
@Autonomous(name = "Basic Autonomous", group = "Autonomous")
public class BasicAutonomous extends LinearOpMode {

    private final Robot robot = new Robot();
    private final ElapsedTime timer = new ElapsedTime();

    public static volatile boolean SKIP_SHOOT = false;
    public static volatile double SHOOT_RPM = 3300;
    public static volatile double SHOOT_WARMUP_SEC = 3.0;
    public static volatile int SHOOT_COUNT = 4;
    public static volatile double SHOOT_DURATION_SEC = .5;
    public static volatile double SHOOT_STANDBY_DURATION = .5;
    public static volatile double SHOOT_FINAL_DURATION_SEC = 2.0;
    public static volatile double NAV_FWD_1 = .1;
    public static volatile double NAV_ROT_1 = -.01;
    public static volatile double NAV_STRAFE_1 = -.1;
    public static volatile double NAV_DURATION_SEC_1 = 0.0;
    public static volatile double NAV_FWD_2 = 0.0;
    public static volatile double NAV_ROT_2 = 0.0;
    public static volatile double NAV_STRAFE_2 = 0.0;
    public static volatile double NAV_DURATION_SEC_2 = 0.0;
    public static volatile double NAV_FWD_3 = 0.0;
    public static volatile double NAV_ROT_3 = 0.0;
    public static volatile double NAV_STRAFE_3 = 0.0;
    public static volatile double NAV_DURATION_SEC_3 = 0.0;
    public static volatile double NAV_FWD_4 = 0.0;
    public static volatile double NAV_ROT_4 = 0.0;
    public static volatile double NAV_STRAFE_4 = 0.0;
    public static volatile double NAV_DURATION_SEC_4 = 0.0;
    public static volatile double NAV_FWD_5 = 0.0;
    public static volatile double NAV_ROT_5 = 0.0;
    public static volatile double NAV_STRAFE_5 = 0.0;
    public static volatile double NAV_DURATION_SEC_5 = 0.0;
    public static volatile double NAV_FWD_6 = 0.0;
    public static volatile double NAV_ROT_6 = 0.0;
    public static volatile double NAV_STRAFE_6 = 0.0;
    public static volatile double NAV_DURATION_SEC_6 = 0.0;
    public static volatile double NAV_FWD_7 = 0.0;
    public static volatile double NAV_ROT_7 = 0.0;
    public static volatile double NAV_STRAFE_7 = 0.0;
    public static volatile double NAV_DURATION_SEC_7 = 0.0;
    public static volatile double NAV_FWD_8 = 0.0;
    public static volatile double NAV_ROT_8 = 0.0;
    public static volatile double NAV_STRAFE_8 = 0.0;
    public static volatile double NAV_DURATION_SEC_8 = 0.0;
    public static volatile boolean NAV_BACK = false;

    private void sleepSec(double sec) {
        sleep((long)(sec * 1000.0));
    }

    private void autoDrive(double fwd, double rot, double strafe, double duration) {
        robot.drive(rot, strafe, fwd);
        sleepSec(duration);
    }

    // Alignment tuning constants (Proportional control
    @Override
    public void runOpMode() {

        // Initialize robot hardware and AprilTag vision
        robot.init(hardwareMap);

        telemetry.addLine("=================================");
        telemetry.addLine("  BASIC AUTONOMOUS INITIALIZED");
        telemetry.addLine("=================================");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            robot.close();
            return;
        }

        // ===============================================
        // STEP 1: Shoot
        // ===============================================
        if (SKIP_SHOOT) {
            telemetry.addLine("Skip step 1: shoot");
            telemetry.update();
        } else {
            telemetry.addLine("Step 1: shoot");
            telemetry.update();
            robot.intakeSystem.setPower(Intake.INTAKE_IN);
            robot.intakeSystem.setTransferRunning(true);
            robot.intakeSystem.updateLoaderPower(false, false);
            robot.shooter.setTargetRPM(SHOOT_RPM);
            sleepSec(SHOOT_WARMUP_SEC);
            int i;
            for (i = 0; i < SHOOT_COUNT; i++) {
                robot.intakeSystem.updateLoaderPower(true, false);
                sleepSec(SHOOT_DURATION_SEC);
                robot.intakeSystem.updateLoaderPower(true, true);
                sleepSec(SHOOT_STANDBY_DURATION);
            }
            robot.intakeSystem.updateLoaderPower(true, false);
            sleepSec(SHOOT_FINAL_DURATION_SEC);
            robot.intakeSystem.updateLoaderPower(false, false);
            telemetry.addLine("Step 2: move");
            telemetry.update();
        }
        // ===============================================
        // STEP 2: Drive sections
        // ===============================================
        autoDrive(NAV_FWD_1, NAV_ROT_1, NAV_STRAFE_1, NAV_DURATION_SEC_1);
        autoDrive(NAV_FWD_2, NAV_ROT_2, NAV_STRAFE_2, NAV_DURATION_SEC_2);
        autoDrive(NAV_FWD_3, NAV_ROT_3, NAV_STRAFE_3, NAV_DURATION_SEC_3);
        autoDrive(NAV_FWD_4, NAV_ROT_4, NAV_STRAFE_4, NAV_DURATION_SEC_4);
        autoDrive(NAV_FWD_5, NAV_ROT_5, NAV_STRAFE_5, NAV_DURATION_SEC_5);
        autoDrive(NAV_FWD_6, NAV_ROT_6, NAV_STRAFE_6, NAV_DURATION_SEC_6);
        autoDrive(NAV_FWD_7, NAV_ROT_7, NAV_STRAFE_7, NAV_DURATION_SEC_7);
        autoDrive(NAV_FWD_8, NAV_ROT_8, NAV_STRAFE_8, NAV_DURATION_SEC_8);
        autoDrive(0.0, 0.0, 0.0, 0.0);

        telemetry.addLine("=================================");
        telemetry.addLine("    AUTONOMOUS PATH COMPLETED    ");
        telemetry.addLine("=================================");
        telemetry.update();

        if (NAV_BACK) {
            telemetry.addLine("will return to origin");
            telemetry.update();
            sleepSec(2.0);
            autoDrive(-NAV_FWD_8, -NAV_ROT_8, -NAV_STRAFE_8, NAV_DURATION_SEC_8);
            autoDrive(-NAV_FWD_7, -NAV_ROT_7, -NAV_STRAFE_7, NAV_DURATION_SEC_7);
            autoDrive(-NAV_FWD_6, -NAV_ROT_6, -NAV_STRAFE_6, NAV_DURATION_SEC_6);
            autoDrive(-NAV_FWD_5, -NAV_ROT_5, -NAV_STRAFE_5, NAV_DURATION_SEC_5);
            autoDrive(-NAV_FWD_4, -NAV_ROT_4, -NAV_STRAFE_4, NAV_DURATION_SEC_4);
            autoDrive(-NAV_FWD_3, -NAV_ROT_3, -NAV_STRAFE_3, NAV_DURATION_SEC_3);
            autoDrive(-NAV_FWD_2, -NAV_ROT_2, -NAV_STRAFE_2, NAV_DURATION_SEC_2);
            autoDrive(-NAV_FWD_1, -NAV_ROT_1, -NAV_STRAFE_1, NAV_DURATION_SEC_1);
            autoDrive(0.0, 0.0, 0.0, 0.0);
            telemetry.addLine("back home");
            telemetry.update();
        }

        robot.close();
    }
}
