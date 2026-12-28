package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.subsystems.Robot;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.function.DoubleConsumer;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class AutonomousShotTest {
    private long nowNanos;
    private final BlueAutonomousOne auto = new BlueAutonomousOne() {
        @Override ElapsedTime newMechanismTimer() {
            return new ElapsedTime() {
                @Override protected long nsNow() { return nowNanos; }
            };
        }
    };
    private final BlueAutonomousOneTest.FixedLocalizer localizer = new BlueAutonomousOneTest.FixedLocalizer();
    private final BlueAutonomousOneTest.RecordingDrive drive = new BlueAutonomousOneTest.RecordingDrive();
    private double shooterPower;
    private double intakePower;
    private double flowerRampPosition = Double.NaN;

    @Before public void configureDrive() {
        auto.follower = new Follower(localizer, drive, new Foresight(Constants.foresightConfig));
        auto.follower.setPose(auto.startPose());
    }

    @Test public void stopsAtPathEndBeforeShootingAndResumesOnlyAfterShot() {
        auto.mechanisms = new AutoMechanisms(hardware(true), auto.alliance());
        Pose start = auto.startPose();
        Pose target = start.withY(130);
        Pose next = target.withX(110);
        Scheduler.reset();
        try {
            Scheduler.schedule(sequential(
                    auto.drive(Paths.line(start, target).linear(start, target)),
                    auto.shoot(0.15),
                    auto.drive(Paths.line(target, next).linear(target, next))));
            tick();
            tick();
            assertTrue(drive.last.strafe() < 0);

            // The path can reach its end window while the chassis is still rolling.
            localizer.setVelocity(new Velocity(0, -4, 0));
            auto.follower.setPose(target);
            for (int i = 0; i < 20 && !auto.follower.atParametricEnd(); i++) tick();
            assertTrue(auto.follower.atParametricEnd());
            assertEquals("No shooting while coasting", 0.0, shooterPower, 0.0);
            assertStopped();
            localizer.setVelocity(new Velocity(0, 0, 0.5));
            tick();
            assertEquals("No feeding while turning", 0.0, intakePower, 0.0);

            localizer.setVelocity(Velocity.zero());
            for (int i = 0; i < 5; i++) tick();
            assertTrue(shooterPower != 0 && intakePower != 0);
            auto.follower.setPose(target.withX(target.x() + 0.3));
            tick();
            assertStopped();
            advanceMillis(150);
            assertEquals(0.0, shooterPower, 0.0);
            assertEquals(0.0, intakePower, 0.0);
            assertTrue("Next leg should drive forward", drive.last.forward() > 0);
        } finally {
            Scheduler.reset();
            auto.follower.stop();
            auto.mechanisms.stop();
        }
    }

    @Test public void blueOneBrakesForBothShotsAndTheIntakeExtension() {
        auto.mechanisms = new AutoMechanisms(hardware(true), auto.alliance());
        Scheduler.reset();
        try {
            Scheduler.schedule(auto.autoRoutine());
            advanceRoute();
            assertTrue("Path 1", drive.last.strafe() < 0);
            arriveAtTarget();
            assertStationaryShot();
            advanceMillis(3999);
            assertStationaryShot();
            advanceMillis(1);

            assertTrue("Path 2", drive.last.forward() > 0);
            assertEquals(0.0, shooterPower, 0.0);
            assertTrue(intakePower != 0);
            drive.brakeRequested = false;
            localizer.setVelocity(new Velocity(4, 0, 0));
            arriveAtTarget();
            advanceMillis(2000); // Time spent rolling must not count toward the 1.5 seconds.
            assertStopped();
            assertTrue(intakePower != 0);
            localizer.setVelocity(Velocity.zero());
            advanceRoute();
            auto.follower.setPose(auto.follower.pose().withY(134.5));
            advanceMillis(1499);
            assertStopped();
            assertTrue(intakePower != 0);
            advanceMillis(1);

            assertTrue("Path 3", drive.last.forward() < 0);
            assertEquals(0.0, intakePower, 0.0);
            drive.brakeRequested = false;
            arriveAtTarget();
            assertStationaryShot();
            advanceMillis(3999);
            assertStationaryShot();
            advanceMillis(1);
            assertEquals(0.0, shooterPower, 0.0);
            assertEquals(0.0, intakePower, 0.0);
            assertTrue("Path 4", drive.last.strafe() < 0);
        } finally {
            Scheduler.reset();
            auto.follower.stop();
            auto.mechanisms.stop();
        }
    }

    private void advanceMillis(long millis) {
        nowNanos += millis * 1_000_000L;
        advanceRoute();
    }

    private void arriveAtTarget() {
        auto.follower.setPose(auto.follower.currentPath().endPose());
        advanceRoute();
    }

    private void advanceRoute() {
        for (int i = 0; i < 20; i++) tick();
    }

    private void assertStationaryShot() {
        assertStopped();
        assertTrue(shooterPower != 0 && intakePower != 0);
    }

    @Test public void readinessBasedShotAlsoBrakesBeforeSpinUp() {
        auto.mechanisms = new AutoMechanisms(hardware(true), auto.alliance());
        localizer.setVelocity(new Velocity(2, 0, 0));
        Scheduler.reset();
        try {
            Scheduler.schedule(auto.shoot());
            for (int i = 0; i < 5; i++) tick();
            assertStopped();
            assertEquals(0.0, shooterPower, 0.0);
            localizer.setVelocity(Velocity.zero());
            for (int i = 0; i < 5; i++) tick();
            assertTrue(shooterPower != 0);
            assertStopped();
        } finally {
            Scheduler.reset();
            auto.mechanisms.stop();
        }
    }

    private void assertStopped() {
        assertTrue("Brakes requested before the shot", drive.brakeRequested);
        assertEquals(0.0, drive.last.forward(), 0.0);
        assertEquals(0.0, drive.last.strafe(), 0.0);
        assertEquals(0.0, drive.last.turn(), 0.0);
        assertTrue(auto.follower.idle());
    }

    @Test public void timedShotPowersBothFromSpinUpUntilOneDeadline() {
        auto.mechanisms = new AutoMechanisms(hardware(true), auto.alliance());
        Scheduler.reset();
        try {
            Command shot = auto.shoot(0.15);
            Scheduler.schedule(shot);
            for (int i = 0; i < 5; i++) tick();
            assertTrue(shooterPower != 0);
            assertTrue(intakePower != 0);
            assertFalse(shot.done());

            advanceMillis(150);
            assertTrue(shot.done());
            assertEquals(0.0, shooterPower, 0.0);
            assertEquals(0.0, intakePower, 0.0);
        } finally {
            Scheduler.reset();
            auto.mechanisms.stop();
        }
    }

    @Test public void blueOneWaitsFourSecondsBeforePathTwoEvenWithoutShooter() {
        auto.mechanisms = new AutoMechanisms(hardware(false), auto.alliance());
        Scheduler.reset();
        try {
            Scheduler.schedule(auto.autoRoutine());
            advanceRoute();
            assertTrue("Path 1", drive.last.strafe() < 0);
            arriveAtTarget();
            assertStopped();
            advanceMillis(3999);
            assertStopped();
            assertEquals(0.0, intakePower, 0.0);
            advanceMillis(1);
            assertTrue("Path 2 starts after the full stop", drive.last.forward() > 0);
            assertTrue(intakePower != 0);
        } finally {
            Scheduler.reset();
            auto.follower.stop();
            auto.mechanisms.stop();
        }
    }

    @Test public void losingFeedPermissionStopsMotorsButDoesNotShortenTheWait() {
        boolean original = AutoMechanisms.FEED_IF_HIVE_UNKNOWN;
        auto.mechanisms = new AutoMechanisms(hardware(true), auto.alliance());
        Scheduler.reset();
        try {
            AutoMechanisms.FEED_IF_HIVE_UNKNOWN = true;
            Command shot = auto.shoot(4.0);
            Scheduler.schedule(shot);
            advanceRoute();
            assertStationaryShot();
            AutoMechanisms.FEED_IF_HIVE_UNKNOWN = false;
            advanceMillis(1000);
            assertEquals(0.0, shooterPower, 0.0);
            assertEquals(0.0, intakePower, 0.0);
            advanceMillis(2999);
            assertStopped();
            assertFalse(shot.done());
            advanceMillis(1);
            assertTrue(shot.done());
        } finally {
            AutoMechanisms.FEED_IF_HIVE_UNKNOWN = original;
            Scheduler.reset();
            auto.mechanisms.stop();
        }
    }

    @Test public void flowerRampCommandsDeployRetractAndResetOnStop() {
        auto.mechanisms = new AutoMechanisms(hardware(false), auto.alliance());
        Scheduler.reset();
        try {
            assertFalse(auto.mechanisms.isFlowerRampDeployed());
            assertEquals(Robot.FLOWER_RAMP_RETRACTED, flowerRampPosition, 0.0);

            Scheduler.schedule(auto.deployFlowerRamp());
            tick();
            assertTrue(auto.mechanisms.isFlowerRampDeployed());
            assertEquals(Robot.FLOWER_RAMP_DEPLOYED, flowerRampPosition, 0.0);

            Scheduler.schedule(auto.retractFlowerRamp());
            tick();
            assertFalse(auto.mechanisms.isFlowerRampDeployed());
            assertEquals(Robot.FLOWER_RAMP_RETRACTED, flowerRampPosition, 0.0);

            Scheduler.schedule(auto.deployFlowerRamp());
            tick();
            assertTrue(auto.mechanisms.isFlowerRampDeployed());
        } finally {
            Scheduler.reset();
            auto.mechanisms.stop();
        }
        assertFalse(auto.mechanisms.isFlowerRampDeployed());
        assertEquals(Robot.FLOWER_RAMP_RETRACTED, flowerRampPosition, 0.0);
    }

    private void tick() {
        auto.follower.update(0.02);
        Scheduler.execute();
        auto.mechanisms.update(auto.follower.pose());
    }

    private HardwareMap hardware(boolean withShooter) {
        CRServo shooter = recordPower(CRServo.class, power -> shooterPower = power);
        DcMotor intake = recordPower(DcMotor.class, power -> intakePower = power);
        Servo flowerRamp = recordPosition(pos -> flowerRampPosition = pos);
        return new HardwareMap(null, null) {
            @Override public <T> T tryGet(Class<? extends T> type, String name) {
                if (withShooter && name.equals("shooter")) return type.cast(shooter);
                if (name.equals("intake")) return type.cast(intake);
                if (name.equals("flowerRamp")) return type.cast(flowerRamp);
                return null;
            }

            @Override public <T> T get(Class<? extends T> type, String name) {
                return tryGet(type, name);
            }
        };
    }

    private static <T> T recordPower(Class<T> type, DoubleConsumer record) {
        return type.cast(Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{type},
                (proxy, method, args) -> {
                    if (method.getName().equals("setPower")) record.accept((double) args[0]);
                    if (method.getReturnType() == void.class) return null;
                    throw new UnsupportedOperationException(method.getName());
                }));
    }

    private static Servo recordPosition(DoubleConsumer record) {
        return (Servo) Proxy.newProxyInstance(Servo.class.getClassLoader(), new Class<?>[]{Servo.class},
                (proxy, method, args) -> {
                    if (method.getName().equals("setPosition")) record.accept((double) args[0]);
                    if (method.getReturnType() == void.class) return null;
                    throw new UnsupportedOperationException(method.getName());
                });
    }
}
