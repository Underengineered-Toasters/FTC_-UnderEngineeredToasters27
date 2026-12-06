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
    public static volatile double INTAKE_OUT = -1.0;
    public static volatile double INTAKE_STOP = 0.0;

    public static volatile double TRANSFER_POWER = 1.0;

    private DcMotor intakeMotor;
    private DcMotor transferMotor;

    private boolean reversed = false;

    // =========================
    // Initialize
    // =========================

    public void init(HardwareMap hardwareMap) {
        transferMotor = hardwareMap.tryGet(DcMotor.class, "transfer");
        if (transferMotor != null) {
            setTransferRunning(false);
            transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        intakeMotor = hardwareMap.get(DcMotor.class, "intake");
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

    /** Runs the transfer motor to feed the shooter when requested. */
    public void setTransferRunning(boolean running) {
        if (transferMotor != null) {
            double power = running ? TRANSFER_POWER : 0.0;
            transferMotor.setPower(reversed ? -power : power);
        }
    }

    public void setReversed(boolean reversed) {
        this.reversed = reversed;
    }

    public boolean isReversed() {
        return reversed;
    }

    public boolean hasTransferMotor() {
        return transferMotor != null;
    }

    // =========================
    // Getters
    // =========================

    public double getPower() {
        return intakeMotor != null ? intakeMotor.getPower() : 0.0;
    }
}
