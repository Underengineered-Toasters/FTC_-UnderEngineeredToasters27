package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Config
public class Intake {

    // =========================
    // Intake Power Constants
    // =========================

    public static volatile double INTAKE_IN = -1.0;
    public static volatile double INTAKE_OUT = 1.0;
    public static volatile double INTAKE_STOP = 0.0;

    // One motor drives both the intake and the transfer.
    private DcMotor intakeMotor;
    private boolean reversed = false;

    // =========================
    // Initialize
    // =========================

    public void init(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        stopIntake();
    }

    // =========================
    // Intake Controls
    // =========================

    /**
     * Sets power to the intake motor.
     */
    public void setPower(double power) {
        if (intakeMotor != null) {
            intakeMotor.setPower(reversed ? -power : power);
        }
    }

    public void intakeIn() {
        setPower(INTAKE_IN);
    }

    public void intakeOut() {
        setPower(INTAKE_OUT);
    }

    public void stopIntake() {
        setPower(INTAKE_STOP);
    }

    public void setRunning(boolean running) {
        setPower(running ? INTAKE_IN : INTAKE_STOP);
    }

    public void setReversed(boolean reversed) {
        this.reversed = reversed;
    }

    public boolean isReversed() {
        return reversed;
    }

    public boolean isAvailable() {
        return intakeMotor != null;
    }

    // =========================
    // Getters
    // =========================

    public double getPower() {
        return intakeMotor != null ? intakeMotor.getPower() : 0.0;
    }
}
