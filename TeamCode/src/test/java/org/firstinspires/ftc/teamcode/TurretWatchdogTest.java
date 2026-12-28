package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;

import org.firstinspires.ftc.teamcode.robot.subsystems.TurretWatchdog;
import org.junit.Test;

public class TurretWatchdogTest {
    @Test public void deadEncoderTrips() {
        TurretWatchdog watchdog = new TurretWatchdog();
        assertNull(watchdog.check(0.3, 0, 0.0));
        assertNotNull(watchdog.check(0.3, 0, 1.0));
        assertNotNull(watchdog.check(0.0, 0, 2.0));
    }

    @Test public void backwardsEncoderTrips() {
        TurretWatchdog watchdog = new TurretWatchdog();
        watchdog.check(0.3, 0, 0.0);
        assertNotNull(watchdog.check(0.3, -150, 0.1));
    }

    @Test public void healthyEncoderDoesNotTrip() {
        TurretWatchdog watchdog = new TurretWatchdog();
        for (int i = 0; i < 100; i++) assertNull(watchdog.check(-0.3, -10 * i, 0.1 * i));
    }
}
