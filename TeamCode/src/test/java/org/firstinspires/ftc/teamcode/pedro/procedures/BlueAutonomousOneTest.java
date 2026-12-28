package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.api.Paths;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;

import static com.pedropathing.ivy.commands.Commands.instant;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class BlueAutonomousOneTest {
    @Test
    public void blueOneAndFourStartWithShooterFacingRight() {
        assertEquals(-90.0, new BlueAutonomousOne().turretZeroOffsetDeg(), 0.0);
        assertEquals(-90.0, new BlueAutonomousFour().turretZeroOffsetDeg(), 0.0);
        assertEquals(AutoMechanisms.TURRET_ZERO_OFFSET_DEG,
                new BlueAutonomousTwo().turretZeroOffsetDeg(), 0.0);
    }

    @Test
    public void firstTwoShootingApproachesAllowThreeQuartersOfAnInch() {
        // Capture the actual route legs so later paths can run without real-time waits.
        List<Path> paths = new ArrayList<>();
        BlueAutonomousOne auto = new BlueAutonomousOne() {
            @Override protected Command drive(Path path) {
                paths.add(path);
                return super.drive(path);
            }
        };
        auto.mechanisms = driveOnlyMechanisms(auto);
        RecordingDrive drive = new RecordingDrive();
        Follower follower = new Follower(new FixedLocalizer(), drive,
                new Foresight(Constants.foresightConfig));
        auto.follower = follower;
        Pose start = auto.startPose();
        follower.setPose(start);
        double normalTolerance = Constants.foresightConfig.parametricTConstraint.get();
        Scheduler.reset();
        try {
            auto.autoRoutine();
            follower.follow(paths.get(0));
            advance(auto);
            assertTrue("Path 1 should command a right strafe", drive.last.strafe() < 0);
            follower.setPose(start.withY(130.76));
            advance(auto);
            assertFalse("Still outside the opening tolerance", follower.atParametricEnd());

            follower.setPose(start.withY(130.67));
            advance(auto);
            assertTrue("The reported stall pose should finish the opening", follower.atParametricEnd());
            assertEquals(normalTolerance, Constants.foresightConfig.parametricTConstraint.get(), 0.0);

            Scheduler.reset();
            follower.follow(paths.get(1));
            advance(auto);
            assertEquals(132.0, follower.currentPath().endPose().x(), 0.001);
            assertTrue("Path 2 should command forward motion", drive.last.forward() > 0);
            assertEquals(normalTolerance, Constants.foresightConfig.parametricTConstraint.get(), 0.0);

            // Path 3 runs diagonally from the first intake to the second shot.
            Pose secondTarget = follower.currentPath().endPose();
            follower.follow(paths.get(2));
            Pose thirdTarget = follower.currentPath().endPose();
            follower.setPose(shortOfTarget(secondTarget, thirdTarget, 0.76));
            advance(auto);
            assertFalse("Path 3 should keep driving outside 0.75 inches", follower.atParametricEnd());
            follower.setPose(shortOfTarget(secondTarget, thirdTarget, 0.61));
            advance(auto);
            assertTrue("Path 3 should finish at the reported stall pose", follower.atParametricEnd());
            assertEquals(normalTolerance, Constants.foresightConfig.parametricTConstraint.get(), 0.0);

            follower.follow(paths.get(4));
            Pose fifthTarget = follower.currentPath().endPose();
            assertEquals(129.81, fifthTarget.x(), 0.001);
            follower.setPose(fifthTarget.withX(fifthTarget.x() - 0.25));
            advance(auto);
            assertFalse("Intake must still be within 0.20 inches", follower.atParametricEnd());
            follower.setPose(fifthTarget.withX(fifthTarget.x() - 0.15));
            advance(auto);
            assertTrue("Intake should finish 0.15 inches short", follower.atParametricEnd());
            assertEquals(normalTolerance, Constants.foresightConfig.parametricTConstraint.get(), 0.0);
        } finally {
            Scheduler.reset();
            follower.stop();
            auto.mechanisms.stop();
        }
    }

    @Test
    public void blueFourSettlesWithPointEightInchesRemaining() {
        assertOpeningSettles(new BlueAutonomousFour(), 0.80);
    }

    @Test
    public void otherCompetitionOpeningsUseTheSameSettleWindow() {
        assertOpeningSettles(new BlueAutonomousThree(), 0.80);
        assertOpeningSettles(new BlueAutonomousTwo(), 0.80);
        assertOpeningSettles(new BlueAutonomousOne(), 0.80);
        assertOpeningSettles(new RedAutonomousOne(), 0.80);
        assertOpeningSettles(new RedAutonomousTwo(), 0.80);
        assertOpeningSettles(new RedAutonomousThree(), 0.80);
        assertOpeningSettles(new RedAutonomousFour(), 0.80);
    }

    @Test
    public void redOpeningsSettleWhenTheDriverStationShowsOneInchRemaining() {
        // 1.004 inches displays as 1.00 on the Driver Station.
        assertOpeningSettles(new RedAutonomousOne(), 1.004);
        assertOpeningSettles(new RedAutonomousTwo(), 1.004);
        assertOpeningSettles(new RedAutonomousThree(), 1.004);
        assertOpeningSettles(new RedAutonomousFour(), 1.004);
    }

    @Test
    public void redOpeningsSettleAtTheRedTwoReportedDistance() {
        assertOpeningSettles(new RedAutonomousTwo(), 1.137);
        assertOpeningSettles(new RedAutonomousOne(), 1.137);
        assertOpeningSettles(new RedAutonomousThree(), 1.137);
        assertOpeningSettles(new RedAutonomousFour(), 1.137);
    }

    @Test
    public void settledBlueTwoOpeningStopsTheDriveAndAdvancesTheSequence() {
        assertOpeningSettles(new BlueAutonomousTwo(), 0.67);
    }

    @Test
    public void blueOpeningTurnsDuringThirdPathAndHoldsThroughSecondShot() {
        List<Double> targets = new ArrayList<>();
        BlueAutonomousOne auto = new BlueAutonomousOne() {
            private Command sample() {
                return instant(() -> {
                    mechanisms.update(startPose(), turretZeroOffsetDeg());
                    targets.add(mechanisms.turretTargetDeg());
                });
            }

            @Override protected Command drive(Path path) { return sample(); }
            @Override protected Command shoot(double seconds) { return sample(); }
            @Override protected Command intaking(Path path, double seconds) { return sample(); }
        };
        auto.mechanisms = driveOnlyMechanisms(auto);
        Scheduler.reset();
        try {
            Command routine = auto.autoRoutine();
            Scheduler.schedule(routine);
            for (int i = 0; i < 30 && !routine.done(); i++) Scheduler.execute();
            assertTrue(routine.done());
            assertEquals(0.0, targets.get(2), 1e-6);
            assertEquals(-47.07, targets.get(3), 1e-6);
            assertEquals(-47.07, targets.get(4), 1e-6);
            Pose pose = auto.startPose();
            assertEquals(AutoAim.turretTargetDeg(pose.x(), pose.y(), pose.heading(),
                    -90.0, AutoMechanisms.TURRET_LIMIT_DEG), targets.get(5), 1e-6);
        } finally {
            Scheduler.reset();
            auto.mechanisms.stop();
        }
    }

    private static AutoMechanisms driveOnlyMechanisms(PedroAutonomousBase auto) {
        return new AutoMechanisms(new HardwareMap(null, null) {
            @Override public <T> T tryGet(Class<? extends T> type, String name) { return null; }
        }, auto.alliance());
    }

    private static void assertOpeningSettles(PedroAutonomousBase auto, double remaining) {
        auto.mechanisms = driveOnlyMechanisms(auto);
        RecordingDrive drive = new RecordingDrive();
        Follower follower = new Follower(new FixedLocalizer(), drive,
                new Foresight(Constants.foresightConfig));
        auto.follower = follower;
        follower.setPose(auto.startPose());
        PathStallDetector detector = new PathStallDetector();
        Scheduler.reset();
        try {
            Command routine = auto.autoRoutine();
            Scheduler.schedule(routine);
            Scheduler.execute();
            follower.update(0.02);
            Pose endpoint = follower.currentPath().endPose();
            boolean holdsStart = auto instanceof BlueAutonomousOne || auto instanceof BlueAutonomousFour;
            auto.mechanisms.update(follower.pose(), auto.turretZeroOffsetDeg());
            if (holdsStart) assertEquals(0.0, auto.mechanisms.turretTargetDeg(), 1e-6);
            assertEquals(PathStallDetector.Status.TRACKING, auto.updatePathMotion(detector, 0));
            follower.setPose(shortOfTarget(auto.startPose(), endpoint, remaining));
            follower.update(0.02);
            assertFalse(follower.atParametricEnd());
            assertEquals(PathStallDetector.Status.TRACKING, auto.updatePathMotion(detector, 500_000_000L));
            assertEquals(auto.getClass().getSimpleName(), PathStallDetector.Status.SETTLED,
                    auto.updatePathMotion(detector, 750_000_000L));
            Scheduler.execute();
            assertTrue(follower.idle());
            assertTrue(follower.atParametricEnd());
            assertEquals(0.0, drive.last.forward(), 0.0);
            assertEquals(0.0, drive.last.strafe(), 0.0);
            assertEquals(0.0, drive.last.turn(), 0.0);
            assertFalse("The routine must still run its remaining legs", routine.done());
            if (holdsStart) {
                auto.mechanisms.update(follower.pose(), auto.turretZeroOffsetDeg());
                assertEquals(0.0, auto.mechanisms.turretTargetDeg(), 1e-6);
            }
        } finally {
            Scheduler.reset();
            follower.stop();
            auto.mechanisms.stop();
        }
    }

    @Test
    public void intakeContinuesAfterArrivalThenStops() throws InterruptedException {
        double original = AutoMechanisms.INTAKE_AFTER_PATH_SECONDS;
        try {
            AutoMechanisms.INTAKE_AFTER_PATH_SECONDS = 0.10;
            checkIntakeAfterArrival(0.20, null);
            AutoMechanisms.INTAKE_AFTER_PATH_SECONDS = 3.0;
            checkIntakeAfterArrival(48, 0.10);
            checkIntakeAfterArrival(48, 0.0);
            assertEquals(3.0, AutoMechanisms.INTAKE_AFTER_PATH_SECONDS, 0.0);
        } finally {
            AutoMechanisms.INTAKE_AFTER_PATH_SECONDS = original;
        }
    }

    private static void checkIntakeAfterArrival(double inches, Double overrideSeconds)
            throws InterruptedException {
        BlueAutonomousOne auto = new BlueAutonomousOne();
        double[] power = {0};
        DcMotor intake = (DcMotor) Proxy.newProxyInstance(DcMotor.class.getClassLoader(),
                new Class<?>[]{DcMotor.class}, (proxy, method, args) -> {
                    if (method.getReturnType() != void.class) throw new UnsupportedOperationException(method.getName());
                    if (method.getName().equals("setPower")) power[0] = (double) args[0];
                    return null;
                });
        auto.mechanisms = new AutoMechanisms(new HardwareMap(null, null) {
            @Override public <T> T tryGet(Class<? extends T> type, String name) {
                return name.equals("intake") ? type.cast(intake) : null;
            }
            @Override public <T> T get(Class<? extends T> type, String name) {
                return tryGet(type, name);
            }
        }, auto.alliance());
        auto.follower = new Follower(new FixedLocalizer(), new RecordingDrive(),
                new Foresight(Constants.foresightConfig));
        Pose start = auto.startPose();
        Pose end = start.withX(start.x() + inches);
        auto.follower.setPose(start);
        Scheduler.reset();
        try {
            Path path = Paths.line(start, end).linear(start, end);
            Command collect = overrideSeconds == null
                    ? auto.intaking(path) : auto.intaking(path, overrideSeconds);
            Scheduler.schedule(collect);
            advance(auto);
            assertTrue("Collect while driving", power[0] != 0);
            auto.follower.setPose(end);
            advance(auto);
            assertTrue(auto.follower.atParametricEnd());
            if (overrideSeconds == null || overrideSeconds > 0) {
                assertTrue("Keep collecting at arrival", power[0] != 0);
                assertFalse(collect.done());
                Thread.sleep(125); // The SDK timer runs independently of simulated follower updates.
                advance(auto);
            }
            assertEquals(0.0, power[0], 0.0);
            assertTrue("Collection ends when the intake stops", collect.done());
        } finally {
            Scheduler.reset();
            auto.follower.stop();
            auto.mechanisms.stop();
        }
    }

    private static Pose shortOfTarget(Pose from, Pose to, double inches) {
        double fraction = inches / from.distance(to);
        return to.withX(to.x() + fraction * (from.x() - to.x()))
                .withY(to.y() + fraction * (from.y() - to.y()));
    }

    private static void advance(BlueAutonomousOne auto) {
        for (int i = 0; i < 20; i++) {
            auto.follower.update(0.02);
            Scheduler.execute();
            auto.mechanisms.update(auto.follower.pose());
        }
    }

    static final class FixedLocalizer implements Localizer {
        private MotionState state = MotionState.zero();
        void setVelocity(Velocity velocity) {
            state = MotionState.ofVelocity(state.pose(), velocity);
        }
        @Override public void setPose(Pose pose) { state = state.withPose(pose); }
        @Override public MotionState state() { return state; }
        @Override public void update() { }
        @Override public void reset() { state = MotionState.zero(); }
    }

    static final class RecordingDrive implements Drivetrain {
        DrivePowers last = DrivePowers.zero();
        boolean brakeRequested;
        @Override public void drive(DrivePowers powers, boolean manual) { last = powers; }
        @Override public void stop() { last = DrivePowers.zero(); }
        @Override public void stop(boolean brake) {
            brakeRequested = brake;
            stop();
        }
        @Override public double maxScaling(DrivePowers a, DrivePowers b) { return 1.0; }
        @Override public double interpolateVelocity(double x, double y, double angle) { return x; }
        @Override public Map<String, Object> debug() { return Collections.emptyMap(); }
    }
}
