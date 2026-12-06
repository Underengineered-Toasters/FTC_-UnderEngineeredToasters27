package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Forward Autonomous", group = "Autonomous")
public class ForwardParkingAutonomous extends BasicParkingAutonomous {
    @Override
    public void drive() {
        driveInches(10,0.3);
    }
}
