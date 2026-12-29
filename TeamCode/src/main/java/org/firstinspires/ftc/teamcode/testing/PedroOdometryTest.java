package org.firstinspires.ftc.teamcode.testing;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Read-only Pedro pose display (no driving: the idle follower commands zero drive power).
 * Leave the robot still and read the "noise" lines: they show how far each value has wandered
 * since the last reset. A still robot should stay within a few hundredths of an inch and a
 * few tenths of a degree. A: reset pose and noise window.
 */
@TeleOp(name = "Pedro Odometry Test", group = "Testing")
public class PedroOdometryTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry.addLine("Keep the robot still: the Pinpoint IMU calibrates during init.");
        telemetry.update();
        Follower follower = Constants.create(hardwareMap);
        GoBildaPinpointDriver pinpoint =
                hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());

        DcMotorEx[] driveMotors = new DcMotorEx[Constants.DRIVE_MOTOR_NAMES.length];
        for (int i = 0; i < driveMotors.length; i++) {
            driveMotors[i] = hardwareMap.get(DcMotorEx.class, Constants.DRIVE_MOTOR_NAMES[i]);
        }
        double minVoltage = Double.MAX_VALUE;

        waitForStart();
        follower.setPose(Pose.zero());

        Window window = new Window();
        ElapsedTime loopTimer = new ElapsedTime();
        boolean previousA = false;

        while (opModeIsActive()) {
            if (gamepad1.a && !previousA) {
                follower.setPose(Pose.zero());
                window = new Window();
            }
            previousA = gamepad1.a;

            follower.update();
            Pose pose = follower.pose();
            window.add(pose.x(), pose.y(), Math.toDegrees(pose.heading()),
                    pinpoint.getEncoderX(), pinpoint.getEncoderY());

            telemetry.addData("Status", "Running (A resets pose and noise window)");
            telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
            telemetry.addData("Loop time (ms)", "%.1f", loopTimer.milliseconds());
            loopTimer.reset();
            telemetry.addData("X", "%.3f", pose.x());
            telemetry.addData("Y", "%.3f", pose.y());
            telemetry.addData("Heading (deg)", "%.2f", Math.toDegrees(pose.heading()));
            telemetry.addData("X pod raw ticks", pinpoint.getEncoderX());
            telemetry.addData("Y pod raw ticks", pinpoint.getEncoderY());
            // The idle follower commands 0 power, so every motor should read ~0 A here.
            double voltage = batteryVoltage();
            minVoltage = Math.min(minVoltage, voltage);
            telemetry.addData("Battery (V)", "%.2f (lowest %.2f)", voltage, minVoltage);
            for (int i = 0; i < driveMotors.length; i++) {
                DcMotorEx motor = driveMotors[i];
                telemetry.addData(Constants.DRIVE_MOTOR_NAMES[i], "power %.2f | %.2f A | %s",
                        motor.getPower(), motor.getCurrent(CurrentUnit.AMPS), motor.getMode());
            }
            telemetry.addLine("--- noise since reset (max - min) ---");
            telemetry.addData("X noise (in)", "%.3f", window.xRange());
            telemetry.addData("Y noise (in)", "%.3f", window.yRange());
            telemetry.addData("Heading noise (deg)", "%.2f", window.headingRange());
            telemetry.addData("X pod tick noise", "%d", window.xTickRange());
            telemetry.addData("Y pod tick noise", "%d", window.yTickRange());
            telemetry.update();
        }
        follower.stop();
    }

    private double batteryVoltage() {
        double lowest = Double.MAX_VALUE;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double v = sensor.getVoltage();
            if (v > 0) lowest = Math.min(lowest, v);
        }
        return lowest == Double.MAX_VALUE ? 0.0 : lowest;
    }

    /** Tracks min/max of each reading since the last reset. */
    private static final class Window {
        private double minX = Double.MAX_VALUE, maxX = -Double.MAX_VALUE;
        private double minY = Double.MAX_VALUE, maxY = -Double.MAX_VALUE;
        private double minH = Double.MAX_VALUE, maxH = -Double.MAX_VALUE;
        private int minTx = Integer.MAX_VALUE, maxTx = Integer.MIN_VALUE;
        private int minTy = Integer.MAX_VALUE, maxTy = Integer.MIN_VALUE;

        void add(double x, double y, double headingDeg, int ticksX, int ticksY) {
            minX = Math.min(minX, x); maxX = Math.max(maxX, x);
            minY = Math.min(minY, y); maxY = Math.max(maxY, y);
            minH = Math.min(minH, headingDeg); maxH = Math.max(maxH, headingDeg);
            minTx = Math.min(minTx, ticksX); maxTx = Math.max(maxTx, ticksX);
            minTy = Math.min(minTy, ticksY); maxTy = Math.max(maxTy, ticksY);
        }

        double xRange() { return maxX - minX; }
        double yRange() { return maxY - minY; }
        double headingRange() { return maxH - minH; }
        int xTickRange() { return maxTx - minTx; }
        int yTickRange() { return maxTy - minTy; }
    }
}
