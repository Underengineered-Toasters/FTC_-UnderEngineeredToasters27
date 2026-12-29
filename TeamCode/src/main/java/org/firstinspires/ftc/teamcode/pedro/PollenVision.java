package org.firstinspires.ftc.teamcode.pedro;

import android.graphics.Color;
import android.util.Size;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.Circle;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.opencv.core.Scalar;

import java.util.List;

/** Shared yellow pollen detector. The caller owns driving and camera lifetime. */
public final class PollenVision implements AutoCloseable {
    public static final String CAMERA_NAME = "Pollen Detection Cam";
    public static final int FRAME_WIDTH = 320;
    private static final int FRAME_HEIGHT = 240;
    private static final double MIN_BLOB_AREA = 100.0;
    private static final double MIN_CIRCULARITY = 0.55;
    /*
     * OpenCV HSV: hue is 0-180, saturation and brightness are 0-255.
     * This deliberately accepts only vivid yellow (about 36-76 degrees), excluding red and blue.
     */
    private static final ColorRange VIVID_YELLOW = new ColorRange(
            ColorSpace.HSV,
            new Scalar(18, 130, 100),
            new Scalar(38, 255, 255)
    );

    private final ColorBlobLocatorProcessor colorLocator;
    private final VisionPortal portal;

    public PollenVision(WebcamName camera, boolean liveView) {
        colorLocator = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(VIVID_YELLOW)
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setDrawContours(true)
                .setBoxFitColor(0)
                .setCircleFitColor(Color.YELLOW)
                .setBlurSize(5)
                .build();

        portal = new VisionPortal.Builder()
                .setCamera(camera)
                .enableLiveView(liveView)
                .setCameraResolution(new Size(FRAME_WIDTH, FRAME_HEIGHT))
                .addProcessor(colorLocator)
                .build();
    }

    public VisionPortal portal() {
        return portal;
    }

    public Circle largestPollen() {
        if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) return null;
        List<ColorBlobLocatorProcessor.Blob> blobs = colorLocator.getBlobs();
        ColorBlobLocatorProcessor.Util.filterByCriteria(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA,
                MIN_BLOB_AREA, Double.MAX_VALUE, blobs);
        ColorBlobLocatorProcessor.Util.filterByCriteria(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CIRCULARITY,
                MIN_CIRCULARITY, 1.0, blobs);

        ColorBlobLocatorProcessor.Blob largest = null;
        for (ColorBlobLocatorProcessor.Blob blob : blobs) {
            if (largest == null || blob.getContourArea() > largest.getContourArea()) largest = blob;
        }
        return largest == null ? null : largest.getCircle();
    }

    @Override public void close() {
        portal.close();
    }
}
