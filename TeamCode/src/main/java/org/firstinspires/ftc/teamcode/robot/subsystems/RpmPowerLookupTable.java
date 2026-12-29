package org.firstinspires.ftc.teamcode.robot.subsystems;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/** Interpolates feedforward power (0.0 to 1.0) from a calibrated RPM -> power table. */
public final class RpmPowerLookupTable {

    public static final class Entry {
        public final double rpm;
        public final double power;

        public Entry(double rpm, double power) {
            this.rpm = rpm;
            this.power = power;
        }
    }

    private final List<Entry> entries;

    public RpmPowerLookupTable(List<Entry> rawEntries) {
        List<Entry> copy = new ArrayList<>(rawEntries);
        copy.sort(Comparator.comparingDouble(e -> e.rpm));
        this.entries = copy;
    }

    public boolean isEmpty() {
        return entries.isEmpty();
    }

    /**
     * Returns interpolated feedforward power for targetRpm, or fallbackPower if the table is empty.
     * Clamps to the lowest/highest table entry outside the calibrated RPM range.
     */
    public double interpolatePower(double targetRpm, double fallbackPower) {
        if (entries.isEmpty()) {
            return fallbackPower;
        }
        if (entries.size() == 1 || targetRpm <= entries.get(0).rpm) {
            return entries.get(0).power;
        }
        Entry last = entries.get(entries.size() - 1);
        if (targetRpm >= last.rpm) {
            return last.power;
        }

        for (int i = 0; i < entries.size() - 1; i++) {
            Entry low = entries.get(i);
            Entry high = entries.get(i + 1);
            if (targetRpm >= low.rpm && targetRpm <= high.rpm) {
                double span = high.rpm - low.rpm;
                if (Math.abs(span) < 1e-9) {
                    return high.power;
                }
                double t = (targetRpm - low.rpm) / span;
                return low.power + t * (high.power - low.power);
            }
        }
        return last.power;
    }
}