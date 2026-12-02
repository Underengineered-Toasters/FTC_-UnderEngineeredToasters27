package org.firstinspires.ftc.teamcode.robot.utils;

import com.arcrobotics.ftclib.util.InterpLUT;

public class ShooterSubsystem {
    private InterpLUT velocityLUT = new InterpLUT();

    public ShooterSubsystem() {
        // 1. Add your experimentally tuned (input, output) data points
        // Example: (distance in inches, target shooter velocity)
        velocityLUT.add(24.0, 1200.0);
        velocityLUT.add(48.0, 1450.0);
        velocityLUT.add(72.0, 1750.0);
        velocityLUT.add(96.0, 2100.0);

        // 2. Generate the interpolation equations (MUST be called before .get())
        velocityLUT.createLUT();
    }

    public double getTargetVelocity(double distanceInches) {
        // 3. Query the table for any intermediate value
        return velocityLUT.get(distanceInches);
    }
}