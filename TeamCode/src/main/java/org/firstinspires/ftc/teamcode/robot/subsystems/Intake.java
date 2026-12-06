package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
public class Intake {

    public static volatile boolean OVERRIDE_ENABLED = false;
    public static volatile double LOADER_POWER = -.8;
    public static volatile double LOADER_POWER_STANDBY = .8;
    public static volatile double LOADER_POWER_REST = 0.0;
    public static volatile double LOADER_REST_POSITION = 0.0;
    public static volatile double LOADER_ACTIVE_POSITION = 1.0;

    // =========================
    // Intake Power Constants
    // =========================

    public static volatile double INTAKE_IN = -1.0;
    public static volatile double INTAKE_OUT = -1.0;
    public static volatile double INTAKE_STOP = 0.0;

    public static volatile double TRANSFER_POWER = 1.0;

    private DcMotor intakeMotor;
    private DcMotor transferMotor;

    private Servo loaderServo;

    private double loaderPosition = LOADER_REST_POSITION;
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

        loaderServo = hardwareMap.tryGet(Servo.class, "loader");
        loaderPosition = LOADER_REST_POSITION;
        if (loaderServo != null) loaderServo.setPosition(loaderPosition);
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

    /** Direct positional-servo control for the competition teleop trigger. */
    public void setLoaderPosition(double position) {
        loaderPosition = Math.max(0.0, Math.min(1.0, position));
        if (loaderServo != null) loaderServo.setPosition(loaderPosition);
    }

    public void setLoaderPower(double power) {
        double amount = Math.max(0.0, Math.min(1.0, Math.abs(power)));
        setLoaderPosition(LOADER_REST_POSITION
                + (LOADER_ACTIVE_POSITION - LOADER_REST_POSITION) * amount);
    }

    public double getLoaderPosition() {
        return loaderPosition;
    }

    /** Compatibility helper for autonomous callers; maps the shoot states to servo positions. */
    public void updateLoaderPower(boolean shoot, boolean standby) {
        if (loaderServo == null) {
            telem.addData("Loader status", "Servo 'loader' not found");
            telem.update();
            return;
        }
        if (!OVERRIDE_ENABLED) {
            setLoaderPosition(LOADER_REST_POSITION);
            telem.addData("Loader status", "Override disabled; stopped");
            telem.addData("Loader position", "%.3f", loaderPosition);
            telem.update();
            return;
        }
        telem.addData("Loader status", "Override enabled");
        double requested = shoot && standby ? LOADER_POWER_STANDBY : shoot ? LOADER_POWER : LOADER_POWER_REST;
        setLoaderPower(requested);
        telem.addData("Loader position", "%.3f", loaderPosition);
        telem.addData("shoot", "%d", shoot ? 1 : 0);
        telem.addData("standby", "%d", standby ? 1 : 0);
        telem.update();
    }

    /** Runs the transfer motor to feed the shooter when requested. */
    public void setTransferRunning(boolean running) {
        if (transferMotor != null) {
            transferMotor.setPower(running ? TRANSFER_POWER : 0.0);
        }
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
