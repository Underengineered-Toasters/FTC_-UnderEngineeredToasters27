package org.firstinspires.ftc.teamcode.robot.teleops;

import android.graphics.Canvas;

import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;

import java.util.Locale;
import java.util.concurrent.TimeUnit;

public class ArducamExposure implements VisionProcessor {
    private String exposureMode = "Unknown";
    private long exposureMs = 0;
    private int gain = 0;

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        return null;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
    }

    public void update(VisionPortal visionPortal) {
        if (visionPortal == null) return;
        try {
            ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
            if (exposureControl != null && exposureControl.isExposureSupported()) {
                exposureMode = exposureControl.getMode().toString();
                exposureMs = exposureControl.getExposure(TimeUnit.MILLISECONDS);
            }
            GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
            if (gainControl != null) {
                gain = gainControl.getGain();
            }
        } catch (Exception ignored) {
        }
    }

    public String status() {
        return String.format(Locale.US, "%s (%d ms, gain %d)", exposureMode, exposureMs, gain);
    }
}
