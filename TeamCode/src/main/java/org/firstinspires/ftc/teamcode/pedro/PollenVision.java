package org.firstinspires.ftc.teamcode.pedro;

import android.graphics.Color;
import android.util.Size;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.Circle;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;

import java.util.List;

/** Detects yellow pollen and exposes the camera portal used by autonomous and teleop. */
public final class PollenVision {
    public static final String CAMERA_NAME = "Webcam1";
    public static final int FRAME_WIDTH = 640;
    public static final int FRAME_HEIGHT = 480;

    private final ColorBlobLocatorProcessor pollenProcessor;
    private final VisionPortal portal;

    public PollenVision(WebcamName camera, boolean enableCameraMonitoringView) {
        pollenProcessor = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(ColorRange.YELLOW)
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setDrawContours(true)
                .setCircleFitColor(Color.GREEN)
                .build();

        portal = new VisionPortal.Builder()
                .setCamera(camera)
                .setCameraResolution(new Size(FRAME_WIDTH, FRAME_HEIGHT))
                .enableLiveView(enableCameraMonitoringView)
                .addProcessor(pollenProcessor)
                .build();
    }

    /** Returns the circle fitted around the largest detected yellow pollen blob, if any. */
    public Circle largestPollen() {
        List<ColorBlobLocatorProcessor.Blob> blobs = pollenProcessor.getBlobs();
        ColorBlobLocatorProcessor.Blob largest = null;
        for (ColorBlobLocatorProcessor.Blob blob : blobs) {
            if (largest == null || blob.getContourArea() > largest.getContourArea()) {
                largest = blob;
            }
        }
        return largest == null ? null : largest.getCircle();
    }

    public VisionPortal portal() {
        return portal;
    }

    public void close() {
        portal.close();
    }
}
