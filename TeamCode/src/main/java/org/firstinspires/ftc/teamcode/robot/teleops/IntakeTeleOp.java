package org.firstinspires.ftc.teamcode.robot.teleops;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;

@TeleOp(name = "Intake TeleOp", group = "TeleOp")
@Disabled
public class IntakeTeleOp extends LinearOpMode {

    private Intake intakeSystem = new Intake();

    @Override
    public void runOpMode() {

        intakeSystem.init(hardwareMap);

        telemetry.addLine("Intake Initialized");
        telemetry.addLine("A = Intake IN");
        telemetry.addLine("B = Intake OUT");
        telemetry.addLine("Release = Stop Intake");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            if (gamepad1.a) {
                intakeSystem.setPower(Intake.INTAKE_IN);
            } else if (gamepad1.b) {
                intakeSystem.setPower(Intake.INTAKE_OUT);
            } else {
                intakeSystem.setPower(Intake.INTAKE_STOP);
            }

            telemetry.addData("Intake Power", intakeSystem.getPower());
            telemetry.update();
        }
    }
}
