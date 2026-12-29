package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

import static com.pedropathing.ivy.commands.Commands.instant;

import static org.firstinspires.ftc.teamcode.pedro.procedures.PathStallDetector.Status.SETTLED;
import static org.firstinspires.ftc.teamcode.pedro.procedures.PathStallDetector.Status.STALLED;
import static org.firstinspires.ftc.teamcode.pedro.procedures.PathStallDetector.Status.TRACKING;
import static org.junit.Assert.assertEquals;

public class PathStallDetectorTest {
    private final Pose start = new Pose(83.2821, 132, 0);
    private final Pose target = start.withY(130);
    private final Path path = Paths.line(start, target).linear(start, target);
    private final PathStallDetector detector = new PathStallDetector();

    @Test public void blueTwoNearEndpointDoesNotAbortTheRoutine() {
        Pose from = new Pose(82.2821, 8, Math.toRadians(270));
        Pose to = new Pose(76.282, 15, Math.toRadians(270));
        Path opening = Paths.line(from, to).linear(from, to);
        Pose stopped = to.withX(to.x() + 0.40).withY(to.y() - 0.50);
        assertEquals(TRACKING, detector.update(opening, from, 0));
        assertEquals(TRACKING, detector.update(opening, stopped, 500_000_000L));
        assertEquals(TRACKING, detector.update(opening, stopped, 749_999_999L));
        assertEquals(SETTLED, detector.update(opening, stopped, 750_000_000L));
        assertEquals(SETTLED, detector.update(opening, stopped, 2_500_000_000L));
    }

    @Test public void shortIntakeGetsAChanceToMoveBeforeSettling() {
        Pose end = start.withY(start.y() - 0.20);
        Path tiny = Paths.line(start, end).linear(start, end);
        assertEquals(TRACKING, detector.update(tiny, start, 0));
        assertEquals(TRACKING, detector.update(tiny, start, 200_000_000L));
        Pose moving = start.withY(start.y() - 0.11);
        assertEquals(TRACKING, detector.update(tiny, moving, 250_000_000L));
        assertEquals(SETTLED, detector.update(tiny, moving, 500_000_000L));
    }

    @Test public void curveUsesActualDistanceAndWrappedHeading() {
        Path curve = Paths.curve(start, start.withX(90), target).linear(start, target);
        Pose close = target.withX(target.x() + 1.0).withHeading(Math.toRadians(359));
        assertEquals(TRACKING, detector.update(curve, close, 0));
        assertEquals(SETTLED, detector.update(curve, close, 250_000_000L));

        // Diagonal error of 1.103 in remains outside the 1.10-inch radius.
        Pose outside = target.withX(target.x() + 0.80).withY(target.y() + 0.76);
        assertEquals(TRACKING, detector.update(curve, outside, 300_000_000L));
        assertEquals(STALLED, detector.update(curve, outside, 2_300_000_000L));
    }

    @Test public void unfinishedTurnAtTheTargetStillStalls() {
        Pose turned = target.withHeading(Math.toRadians(5.1));
        assertEquals(TRACKING, detector.update(path, turned, 0));
        assertEquals(STALLED, detector.update(path, turned, 2_000_000_000L));
    }

    @Test public void blueFourShouldNotAbortWhenStoppedPointEightInchesShort() {
        Pose stopped = target.withY(130.80);
        assertEquals(TRACKING, detector.update(path, stopped, 0));
        assertEquals(SETTLED, detector.update(path, stopped, 2_000_000_000L));
    }

    @Test public void redOneDoesNotAbortAtARoundedOneInchRemaining() {
        Pose from = new Pose(60.7179, 9.2, Math.PI);
        Pose end = from.withY(14);
        Path opening = Paths.line(from, end).linear(from, end);
        Pose stopped = end.withY(12.996);
        assertEquals(TRACKING, detector.update(opening, from, 0));
        assertEquals(TRACKING, detector.update(opening, stopped, 500_000_000L));
        assertEquals(SETTLED, detector.update(opening, stopped, 2_500_000_000L));
    }

    @Test public void redTwoOpeningSettlesAtReportedDistance() {
        Pose from = new Pose(61.7179, 136, Math.PI / 2);
        Pose end = new Pose(67.718, 129, Math.PI / 2);
        Path opening = Paths.line(from, end).linear(from, end);
        Pose stopped = end.withY(end.y() + 1.137);
        assertEquals(TRACKING, detector.update(opening, from, 0));
        assertEquals(TRACKING, detector.update(opening, stopped, 500_000_000L));
        assertEquals(TRACKING, detector.update(opening, stopped, 749_999_999L));
        assertEquals(SETTLED, detector.update(opening, stopped, 2_500_000_000L));
    }

    @Test public void widerWindowRequiresProgressOnTheCurrentLegAndAnAlignedHeading() {
        Pose from = target.withX(target.x() - 9);
        Path approach = Paths.line(from, target).linear(from, target);
        Pose stopped = target.withX(target.x() - 1.137);
        assertStopResult(approach, stopped, STALLED);

        assertEquals(TRACKING, detector.update(approach, from, 0));
        Pose outside = target.withX(target.x() - 1.26);
        assertEquals(TRACKING, detector.update(approach, outside, 500_000_000L));
        assertEquals(STALLED, detector.update(approach, outside, 2_500_000_000L));
        Pose misaligned = stopped.withHeading(Math.toRadians(5.1));
        assertEquals(TRACKING, detector.update(approach, misaligned, 3_000_000_000L));
        assertEquals(STALLED, detector.update(approach, misaligned, 5_000_000_000L));

        // A new leg cannot inherit the previous approach's progress.
        assertEquals(TRACKING, detector.update(path, stopped, 6_000_000_000L));
        assertEquals(STALLED, detector.update(path, stopped, 8_000_000_000L));
    }

    @Test public void allRedLegsSettleNearTheEndpointButRejectUnfinishedTurnsAndObstructions() {
        // Capture the actual paths, including the intake legs, without running the mechanisms.
        List<Path> legs = new ArrayList<>();
        new RedAutonomousOne() {
            @Override protected Command drive(Path path) { return capture(legs, path); }
        }.autoRoutine();
        new RedAutonomousTwo() {
            @Override protected Command drive(Path path) { return capture(legs, path); }
        }.autoRoutine();
        new RedAutonomousThree() {
            @Override protected Command drive(Path path) { return capture(legs, path); }
        }.autoRoutine();
        new RedAutonomousFour() {
            @Override protected Command drive(Path path) { return capture(legs, path); }
        }.autoRoutine();

        assertEquals(25, legs.size());
        for (Path leg : legs) {
            Pose end = leg.endPose();
            Pose near = end.withX(end.x() + 1.004);
            assertStopResult(leg, near, SETTLED);
            assertStopResult(leg, near.withHeading(end.heading() + Math.toRadians(5.1)), STALLED);
            assertStopResult(leg, end.withX(end.x() + 1.11), STALLED);
        }
    }

    private static Command capture(List<Path> legs, Path path) {
        legs.add(path);
        return instant(() -> { });
    }

    private static void assertStopResult(Path leg, Pose stopped, PathStallDetector.Status expected) {
        PathStallDetector detector = new PathStallDetector();
        assertEquals(TRACKING, detector.update(leg, stopped, 0));
        assertEquals(TRACKING, detector.update(leg, stopped, 249_999_999L));
        assertEquals(expected, detector.update(leg, stopped, 2_000_000_000L));
    }

    @Test public void blueFourStopsAfterTwoSecondsAtTheObservedStall() {
        Pose stuck = new Pose(82.56, 131.37, Math.toRadians(359.2));
        assertEquals(TRACKING, detector.update(path, start, 0));
        assertEquals(TRACKING, detector.update(path, stuck, 500_000_000L));
        assertEquals(TRACKING, detector.update(path, stuck.withY(131.38), 2_499_999_999L));
        assertEquals(STALLED, detector.update(path, stuck, 2_500_000_000L));
    }

    @Test public void slowTranslationAndTurnsResetTheTimer() {
        assertEquals(TRACKING, detector.update(path, start, 0));
        assertEquals(TRACKING, detector.update(path, start.withY(131.94), 900_000_000L));
        Pose shifted = start.withY(131.88);
        assertEquals(TRACKING, detector.update(path, shifted, 1_800_000_000L));
        assertEquals(TRACKING, detector.update(path, shifted, 2_400_000_000L));
        Pose turned = shifted.withHeading(Math.toRadians(3));
        assertEquals(TRACKING, detector.update(path, turned, 3_600_000_000L));
        assertEquals(TRACKING, detector.update(path, turned, 4_000_000_000L));
    }

    @Test public void smallHeadingNoiseAcrossZeroDoesNotHideAStall() {
        assertEquals(TRACKING, detector.update(path, start.withHeading(Math.toRadians(359.5)), 0));
        assertEquals(STALLED, detector.update(path, start.withHeading(Math.toRadians(0.5)), 2_000_000_000L));
    }

    @Test public void waitingAndNewPathsDoNotInheritStallTime() {
        assertEquals(TRACKING, detector.update(path, start, 0));
        assertEquals(TRACKING, detector.update(null, start, 4_000_000_000L));
        assertEquals(TRACKING, detector.update(path, start, 5_000_000_000L));
        Path next = Paths.line(target, start).linear(target, start);
        assertEquals(TRACKING, detector.update(next, target, 7_000_000_000L));
        assertEquals(STALLED, detector.update(next, target, 9_000_000_000L));
    }
}
