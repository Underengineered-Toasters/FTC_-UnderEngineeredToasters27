package org.firstinspires.ftc.teamcode.pedro.procedures;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.robot.teleops.HiveTipDetector;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

import static org.firstinspires.ftc.teamcode.robot.teleops.HiveTipDetector.State.TIPPED;
import static org.firstinspires.ftc.teamcode.robot.teleops.HiveTipDetector.State.UNKNOWN;
import static org.firstinspires.ftc.teamcode.robot.teleops.HiveTipDetector.State.UPRIGHT;
import static org.firstinspires.ftc.vision.VisionPortal.CameraState.STREAMING;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class HiveTrackerTest {
    private final AprilTagLibrary game = AprilTagGameDatabase.getCurrentGameTagLibrary();
    private final HiveTracker red = new HiveTracker(AutoAim.Alliance.RED);
    private final HiveTracker blue = new HiveTracker(AutoAim.Alliance.BLUE);

    private AprilTagDetection cluster(int member, double pitch, long time) {
        AprilTagPoseFtc pose = new AprilTagPoseFtc(0, 24, 0, 0, pitch, 0, 24, 0, 0);
        return new AprilTagClusterDetection(50, game.lookupCluster(member), DistanceUnit.INCH,
                pose, null, null, time);
    }

    @Test public void openingWaitRequiresBlueAudienceCapturedAfterArrival() {
        assertFalse(AutoMechanisms.sawBlueAudienceSince(null, 10));
        assertFalse(AutoMechanisms.sawBlueAudienceSince(Arrays.asList(
                cluster(38, 0, 9), cluster(42, 0, 11), cluster(34, 0, 11)), 10));
        assertTrue(AutoMechanisms.sawBlueAudienceSince(Arrays.asList(
                cluster(42, 0, 12), cluster(41, 0, 12)), 10));
    }

    @Test public void sameFrameReportsEachAllianceIndependently() {
        for (int i = 1; i <= HiveTipDetector.REQUIRED_FRAMES; i++) {
            List<AprilTagDetection> frame = Arrays.asList(cluster(42, 3, i), cluster(30, 48, i));
            red.update(i, STREAMING, frame);
            blue.update(i, STREAMING, frame);
        }
        assertEquals(TIPPED, red.state());
        assertEquals(UPRIGHT, blue.state());
        red.update(10, VisionPortal.CameraState.ERROR, null);
        assertEquals(UNKNOWN, red.state());
    }

    @Test public void changingClustersRestartsConfirmation() {
        red.update(1, STREAMING, Collections.singletonList(cluster(30, 40, 1)));
        red.update(2, STREAMING, Collections.singletonList(cluster(31, 40, 2)));
        red.update(3, STREAMING, Collections.singletonList(cluster(34, 40, 3)));
        assertEquals(UNKNOWN, red.state());
        red.update(4, STREAMING, Arrays.asList(cluster(30, 0, 4), cluster(35, 40, 4)));
        red.update(5, STREAMING, Collections.singletonList(cluster(36, 40, 5)));
        assertEquals(TIPPED, red.state());
    }

    @Test public void noPoseWrongAllianceAndRepeatedFramesNeverConfirm() {
        AprilTagDetection missingPose = new AprilTagClusterDetection(25, game.lookupCluster(38),
                DistanceUnit.INCH, null, null, null, 1);
        for (int i = 1; i <= 5; i++) {
            blue.update(i, STREAMING, Arrays.asList(missingPose, cluster(30, 0, i), cluster(42, 40, 1)));
        }
        assertEquals(UNKNOWN, blue.state());
    }
}
