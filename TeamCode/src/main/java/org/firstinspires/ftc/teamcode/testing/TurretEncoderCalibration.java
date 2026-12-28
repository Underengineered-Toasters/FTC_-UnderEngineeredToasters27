package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

/** Manually measure encoder ticks over one full turret revolution. */
@TeleOp(name = "Turret Encoder Calibration", group = "TeleOp")
public class TurretEncoderCalibration extends LinearOpMode {
    private static final double TURRET_POWER = 0.20;

    @Override
    public void runOpMode() {
        DcMotor turret = hardwareMap.get(DcMotor.class, "turret");
        turret.setPower(0.0);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("Mark the turret's starting angle before pressing START.");
        telemetry.addLine("Hold D-pad LEFT or RIGHT to rotate slowly. Release to stop.");
        telemetry.addLine("Rotate exactly one full turn, returning to the mark.");
        telemetry.addLine("Read the absolute encoder change as ticks per turret revolution.");
        telemetry.addLine("RIGHT is positive power: if ticks go DOWN, set Turret.ENCODER_REVERSED = true.");
        telemetry.update();
        waitForStart();

        try {
            while (opModeIsActive()) {
                double power = gamepad1.dpad_left ? -TURRET_POWER
                        : gamepad1.dpad_right ? TURRET_POWER : 0.0;
                turret.setPower(power);

                int ticks = turret.getCurrentPosition();
                telemetry.addData("Turret encoder ticks", ticks);
                telemetry.addData("Absolute ticks from start", Math.abs(ticks));
                telemetry.addData("Commanded power", "%.2f", power);
                telemetry.addLine("Complete one physical 360° turn, then note absolute ticks.");
                telemetry.update();
                idle();
            }
        } finally {
            turret.setPower(0.0);
        }
    }
}
