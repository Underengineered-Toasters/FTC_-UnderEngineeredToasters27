package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Strafe Autonomous", group = "Autonomous")
public class StrafeParkingAutonomous extends BasicParkingAutonomous {
    @Override
    public void drive() {
        strafeInches(-10.0, 0.3);
    }
}
