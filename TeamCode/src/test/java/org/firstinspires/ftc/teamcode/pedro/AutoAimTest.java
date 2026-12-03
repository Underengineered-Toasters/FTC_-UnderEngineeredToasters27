package org.firstinspires.ftc.teamcode.pedro;

import org.firstinspires.ftc.teamcode.pedro.procedures.AutoAim;
import org.junit.Test;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;

public class AutoAimTest {
    private static final double EPS = 1e-6;
    private static final double ZERO_FACES_BACK = 180.0;
    private static final double LIMIT = 170.0;

    @Test public void picksTheNearestHive() {
        assertArrayEquals(new double[] {72.0, AutoAim.HIVE_INSET_FROM_EDGE},
                AutoAim.nearestHive(40, 30), EPS);
        assertArrayEquals(new double[] {72.0, 144.0 - AutoAim.HIVE_INSET_FROM_EDGE},
                AutoAim.nearestHive(40, 110), EPS);
    }

    @Test public void distanceIsMeasuredFromTheShooterExit() {
        // Facing +Y, the shooter exit is 3.6 in behind center, toward the lower HIVE.
        assertEquals(40 - 3.6 - AutoAim.HIVE_INSET_FROM_EDGE,
                AutoAim.distanceToHive(72, 40, Math.PI / 2), EPS);
    }

    @Test public void hiveDirectlyBehindNeedsNoTurretTurn() {
        assertEquals(0.0, AutoAim.turretTargetDeg(72, 40, Math.PI / 2, ZERO_FACES_BACK, LIMIT), EPS);
        assertEquals(0.0, AutoAim.turretTargetDeg(100, AutoAim.HIVE_INSET_FROM_EDGE, 0,
                ZERO_FACES_BACK, LIMIT), EPS);
    }

    @Test public void hiveToTheSideTurnsTheTurretCounterClockwise() {
        // Facing +Y with the HIVE 30 in to the right (+X): it is 90+ deg CCW from the robot back.
        double expected = 90.0 + Math.toDegrees(Math.atan2(3.6, 30.0));
        assertEquals(expected, AutoAim.turretTargetDeg(42, AutoAim.HIVE_INSET_FROM_EDGE,
                Math.PI / 2, ZERO_FACES_BACK, LIMIT), EPS);
    }

    @Test public void hiveStraightAheadIsClampedToTheTurretLimit() {
        assertEquals(LIMIT, AutoAim.turretTargetDeg(72, 100, Math.PI / 2, ZERO_FACES_BACK, LIMIT), EPS);
    }

    @Test public void wrapsIntoHalfOpenRange() {
        assertEquals(180.0, AutoAim.wrapDeg(540), EPS);
        assertEquals(180.0, AutoAim.wrapDeg(-180), EPS);
        assertEquals(170.0, AutoAim.wrapDeg(-190), EPS);
        assertEquals(-90.0, AutoAim.wrapDeg(270), EPS);
    }
}
