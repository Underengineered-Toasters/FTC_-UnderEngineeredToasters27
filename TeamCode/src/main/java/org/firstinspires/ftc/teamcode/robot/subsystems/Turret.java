package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.TouchSensor;

/**
 * Controller for 360-Degree Turret Motor ("turret") and Magnetic Limit Switch ("mag").
 * Rotates the shooter mechanism left and right using D-Pad controls.
 * Tracks position via encoder ticks and supports rotateTo(deg).
 */
public class Turret {

    /**
     * East Loop Components encoder, plugged into the turret motor's encoder port. Set true if the
     * ticks go DOWN while the motor has positive power (see Turret Encoder Calibration).
     */
    public static boolean ENCODER_REVERSED = true;

    private TurretWatchdog watchdog = new TurretWatchdog();
    private String fault;

    private DcMotor turretMotor;
    private TouchSensor limitSwitch;

    public static final double TURRET_SPEED = 0.75;

    public void init(HardwareMap hardwareMap) {
        watchdog = new TurretWatchdog();
        fault = null;

        try {
            turretMotor = hardwareMap.get(DcMotor.class, "turret");
            turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } catch (Exception e) {
            turretMotor = null;
        }

        try {
            limitSwitch = hardwareMap.tryGet(TouchSensor.class, "mag");
        } catch (Exception e) {
            limitSwitch = null;
        }

        stopTurret();
    }

    public void rotateLeft() {
        if (turretMotor != null && turretMotor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
            turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        restartWatchdog();
        drive(-TURRET_SPEED);
    }

    public void rotateRight() {
        if (turretMotor != null && turretMotor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
            turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        restartWatchdog();
        drive(TURRET_SPEED);
    }

    public void rotateTo(double deg) {
        if (turretMotor != null) {
            turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            turretMotor.setTargetPosition((int) (deg * 110.0 / 20.0 / 180.0));
            turretMotor.setPower(0.30);
        }
    }

    /** For automatic aiming: cuts power for good once the encoder stops agreeing with the motor. */
    public void setPower(double power) {
        if (turretMotor != null) {
            double seconds = System.nanoTime() / 1e9;
            fault = watchdog.check(power, getCurrentPosition(), seconds);
            drive(watchdog.output(power, seconds));
        }
    }

    /** Null while healthy. */
    public String getFault() {
        return fault;
    }

    /** Movement by hand controls must not be judged against the automatic aiming direction. */
    private void restartWatchdog() {
        watchdog.check(0.0, getCurrentPosition(), 0.0);
    }

    /** Unchecked, so the driver can still move the turret by hand controls. */
    private void drive(double power) {
        if (turretMotor != null) {
            turretMotor.setPower(power);
        }
    }

    public void stopTurret() {
        setPower(0.0);
    }

    public int getCurrentPosition() {
        if (turretMotor == null) return 0;
        int ticks = turretMotor.getCurrentPosition();
        return ENCODER_REVERSED ? -ticks : ticks;
    }

    public boolean isLimitReached() {
        return limitSwitch != null && limitSwitch.isPressed();
    }

    public double getPower() {
        return turretMotor != null ? turretMotor.getPower() : 0.0;
    }

    public boolean isAvailable() {
        return turretMotor != null;
    }
}
