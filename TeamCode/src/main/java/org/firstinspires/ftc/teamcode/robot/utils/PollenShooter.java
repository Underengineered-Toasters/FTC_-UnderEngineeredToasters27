package org.firstinspires.ftc.teamcode.robot.utils;

public class PollenShooter {
    // { distanceInches, targetRpm } — must be sorted ascending by distanceInches
    private static final double[][] DISTANCE_TO_RPM = {
        { 40.0, 2500.0 },
        { 60.0, 2900.0 },
        { 80.0, 3300.0 }
    };

    // { targetRpm, feedforwardPower } — must be sorted ascending by targetRpm
    private static final double[][] RPM_TO_FEEDFORWARD = {
        { 2500.0, 0.55 },
        { 2900.0, 0.65 },
        { 3300.0, 0.75 }
    };

    public double updateShooter(double distanceInches, double actualRpm,
                                double minOutput, double maxOutput) {
        double targetRpm = interpolate(DISTANCE_TO_RPM, distanceInches);
        double feedforward = interpolate(RPM_TO_FEEDFORWARD, targetRpm);

        // Uses your PIDF method from the screenshot:
        // calculate4(feedforward, target, actual, minOutput, maxOutput)
        return calculate4(feedforward, targetRpm, actualRpm, minOutput, maxOutput);
    }

    private double interpolate(double[][] table, double x) {
        if (table == null || table.length == 0) return 0.0;
        if (table.length == 1 || x <= table[0][0]) return table[0][1];
        if (x >= table[table.length - 1][0]) return table[table.length - 1][1];

        for (int i = 1; i < table.length; i++) {
            if (table[i][0] >= x) {
                double x0 = table[i - 1][0];
                double x1 = table[i][0];
                double y0 = table[i - 1][1];
                double y1 = table[i][1];
                double ratio = (x - x0) / (x1 - x0);
                return y0 + ratio * (y1 - y0);
            }
        }
        return table[table.length - 1][1];
    }

    // Placeholder signature matching your screenshot
    public double calculate4(double feedforward, double target, double actual,
                             double minOutput, double maxOutput) {
        return 0.0;
    }
}