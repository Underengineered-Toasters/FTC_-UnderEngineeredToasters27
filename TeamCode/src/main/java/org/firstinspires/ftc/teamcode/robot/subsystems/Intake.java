package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.CRServo;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
public class Intake {

    public static volatile boolean OVERRIDE_ENABLED = false;
    public static volatile double LOADER_POWER = -.8;
    public static volatile double LOADER_POWER_STANDBY = .8;
    public static volatile double LOADER_POWER_REST = 0.0;

    // =========================
    // Intake Power Constants
    // =========================

    public static volatile double INTAKE_IN = -1.0;
    public static volatile double INTAKE_OUT = -1.0;
    public static volatile double INTAKE_STOP = 0.0;

    public static volatile double TRANSFER_POWER = 1.0;

    private DcMotor intakeMotor;
    private DcMotor transferMotor;

    private CRServo loaderServo;

    private double loaderPower = 0.0;
    private Telemetry telem;

    // =========================
    // Initialize
    // =========================

    public void init(HardwareMap hardwareMap) {
        init(hardwareMap, FtcDashboard.getInstance().getTelemetry());
    }

    public void init(HardwareMap hardwareMap, Telemetry telemetry) {
        telem = telemetry == null
                ? FtcDashboard.getInstance().getTelemetry()
                : new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        transferMotor = hardwareMap.tryGet(DcMotor.class, "transfer");
        if (transferMotor != null) {
            setTransferRunning(false);
            transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        loaderServo = hardwareMap.get(CRServo.class, "loader");
        loaderPower = 0.0;
        loaderServo.setPower(loaderPower);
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
            intakeMotor.setPower(power);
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

    /** Updates continuous loader power; LOADER_POWER_DELTA ramps power per second. */
    public void updateLoaderPower(boolean shoot, boolean standby) {
        if (loaderServo == null) {
            telem.addData("Loader status", "CRServo 'loader' not found");
            telem.update();
            return;
        }
        if (!OVERRIDE_ENABLED) {
            loaderPower = 0.0;
            loaderServo.setPower(loaderPower);
            telem.addData("Loader status", "Override disabled; stopped");
            telem.addData("Loader power applied", "%.3f", loaderPower);
            telem.update();
            return;
        }
        telem.addData("Loader status", "Override enabled");

        double requestedPower = Double.isFinite(LOADER_POWER) ? LOADER_POWER : 0.0;
        double requestedPowerStandby = Double.isFinite(LOADER_POWER) ? LOADER_POWER_STANDBY : 0.0;
        double requestedPowerRest = Double.isFinite(LOADER_POWER) ? LOADER_POWER_REST : 0.0;
        loaderPower = shoot && standby ? requestedPowerStandby : shoot ? requestedPower : requestedPowerRest;
        loaderPower = Math.max(-1.0, Math.min(1.0, loaderPower));

        telem.addData("Loader power target", "%.3f", requestedPower);
        telem.addData("shoot", "%d", shoot ? 1 : 0);
        telem.addData("standby", "%d", standby ? 1 : 0);
        loaderServo.setPower(loaderPower);
        telem.update();
    }

    /** Runs the transfer motor to feed the shooter when requested. */
    public void setTransferRunning(boolean running) {
        if (transferMotor != null) {
            transferMotor.setPower(running ? TRANSFER_POWER : 0.0);
        }
    }

    // =========================
    // Getters
    // =========================

    public double getPower() {
        return intakeMotor != null ? intakeMotor.getPower() : 0.0;
    }
}
