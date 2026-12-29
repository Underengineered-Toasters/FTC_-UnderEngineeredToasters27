package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.robot.teleops.HiveTurretAim;
import org.junit.Test;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

public class HiveTurretAimTest {
    private static final double EPS = 1e-6;

    @Test public void odometryZeroIsTheCornerStartPosition() {
        assertArrayEquals(new double[] {4.0, 6.75}, HiveTurretAim.pivot(0, 0), EPS);
        assertArrayEquals(new double[] {14.0, 26.75}, HiveTurretAim.pivot(10, 20), EPS);
    }

    @Test public void hiveToTheLeftIsPositiveAndTurnsWithHeading() {
        double[] pivot = {59.25, 20.0};
        assertEquals(90, HiveTurretAim.robotRelativeDeg(pivot, 59.25, 53.42, 0), EPS);
        assertEquals(0, HiveTurretAim.robotRelativeDeg(pivot, 59.25, 53.42, Math.PI / 2), EPS);
        assertEquals(-90, HiveTurretAim.robotRelativeDeg(pivot, 59.25, 53.42, Math.PI), EPS);
    }

    @Test public void powerAlwaysReducesTheError() {
        for (double target : new double[] {-120, -10, 10, 120}) {
            double power = HiveTurretAim.power(target, 0);
            double angleAfterMoving = HiveTurretAim.turretAngleDeg((int) Math.copySign(5, power));
            assertEquals(Math.signum(target), Math.signum(angleAfterMoving), EPS);
            assertTrue(Math.abs(power) <= HiveTurretAim.MAX_POWER);
        }
    }

    @Test public void stopsOnTargetAndOnBadOdometry() {
        assertEquals(0, HiveTurretAim.power(30, 29), EPS);
        assertEquals(0, HiveTurretAim.power(Double.NaN, 0), EPS);
    }

    @Test public void neverWindsPastTheCableLimit() {
        assertEquals(170, HiveTurretAim.turretTargetDeg(179), EPS);
        assertEquals(-170, HiveTurretAim.turretTargetDeg(181), EPS);
        // From +170 to -170 it unwinds the long way instead of crossing the back.
        assertEquals(Math.signum(HiveTurretAim.power(-10, 0)),
                Math.signum(HiveTurretAim.power(-170, 170)), EPS);
    }

    @Test public void blueStartAimsAtTheBlueScoringCellToTheRight() {
        double[] start = HiveTurretAim.startPose(true);
        double[] pivot = HiveTurretAim.pivot(start[0], start[1]);
        assertArrayEquals(new double[] {137.25, 140.0}, pivot, EPS);
        assertEquals(-47.0, HiveTurretAim.robotRelativeDeg(pivot, HiveTurretAim.BLUE_HIVE_X,
                HiveTurretAim.SCORING_CELL_Y, start[2]), 0.1);
    }

    @Test public void redStartMirrorsBlue() {
        double[] start = HiveTurretAim.startPose(false);
        double[] pivot = HiveTurretAim.pivot(start[0], start[1]);
        assertArrayEquals(new double[] {6.75, 140.0}, pivot, EPS);
        assertEquals(46.7, HiveTurretAim.robotRelativeDeg(pivot, HiveTurretAim.RED_HIVE_X,
                HiveTurretAim.SCORING_CELL_Y, start[2]), 0.1);
    }
}
