package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.TouchSensor;

/** Manually moves the turret and records its encoder position when the magnetic switch activates. */
@TeleOp(name = "Magnetic Limit Switch Test", group = "Test")
public class MagneticLimitSwitchTest extends LinearOpMode {
    private static final double TURRET_TEST_POWER = 0.15;
    private static final double TURRET_TICKS_PER_DEGREE = 537.7 * (110.0 / 20.0) / 360.0;

    @Override
    public void runOpMode() {
        DcMotor turret = hardwareMap.get(DcMotor.class, "turret");
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        TouchSensor touchLimit = hardwareMap.tryGet(TouchSensor.class, "mag");
        DigitalChannel digitalLimit = touchLimit == null
                ? hardwareMap.tryGet(DigitalChannel.class, "mag") : null;
        if (digitalLimit != null) digitalLimit.setMode(DigitalChannel.Mode.INPUT);
        if (touchLimit == null && digitalLimit == null) {
            telemetry.addLine("Limit switch 'mag' is not configured.");
            telemetry.update();
            return;
        }

        waitForStart();
        boolean magnetWasDetected = touchLimit != null
                ? touchLimit.isPressed() : !digitalLimit.getState();
        Integer detectedTicks = null;
        try {
            while (opModeIsActive()) {
                boolean magnetDetected = touchLimit != null
                        ? touchLimit.isPressed() : !digitalLimit.getState();

                if (magnetDetected && !magnetWasDetected) {
                    detectedTicks = turret.getCurrentPosition();
                    turret.setPower(0.0);
                } else if (detectedTicks == null) {
                    if (gamepad1.dpad_left && !gamepad1.dpad_right) {
                        turret.setPower(-TURRET_TEST_POWER);
                    } else if (gamepad1.dpad_right && !gamepad1.dpad_left) {
                        turret.setPower(TURRET_TEST_POWER);
                    } else {
                        turret.setPower(0.0);
                    }
                } else {
                    turret.setPower(0.0);
                }
                magnetWasDetected = magnetDetected;

                telemetry.addData("Controls", "Hold D-pad left/right to move slowly");
                telemetry.addData("Magnet", magnetDetected ? "DETECTED" : "not detected");
                telemetry.addData("Turret encoder ticks", turret.getCurrentPosition());
                telemetry.addData("Angle from test start (deg)", "%.2f",
                        turret.getCurrentPosition() / TURRET_TICKS_PER_DEGREE);
                if (detectedTicks != null) {
                    telemetry.addData("First detection ticks", detectedTicks);
                    telemetry.addData("First detection angle (deg)", "%.2f",
                            detectedTicks / TURRET_TICKS_PER_DEGREE);
                    telemetry.addLine("Stop and restart to measure again.");
                }
                telemetry.update();
                idle();
            }
        } finally {
            turret.setPower(0.0);
        }
    }
}
