package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.ivy.groups.Groups.sequential;

@Autonomous(name = "RedAutonomousTwo", group = "Autonomous")
public class RedAutonomousTwo extends PedroAutonomousBase {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(58.6614, 10.8093, 270);
    private final Pose gardenEnd = poses.of(13.5686, 10.9092, 270);
    private final Pose pollenEnd = poses.of(15.2816, 46.7448, 180);
    private final Pose pollenControl = poses.of(20.811, 53.3767, 0);
    private final Pose returnEnd = poses.of(36.3087, 33.962, 180);
    private final Pose returnControl = poses.of(23.3985, 31.6416, 0);
    private final Pose parkEnd = poses.of(11.0715, 96.2541, 180);
    private final Pose parkControl = poses.of(10.3131, 65.4271, 0);

    @Override protected AutoAim.Alliance alliance() { return AutoAim.Alliance.RED; }
    @Override protected Pose startPose() { return start; }

    @Override
    protected Command autoRoutine() {
        return sequential(
                // Shoot from rest. The former 0.35-inch move could stall before the shot.
                shoot(),
                intaking(startToGarden()),
                intaking(shootToPollen()),
                drive(pollenToShoot()), shoot(),
                drive(park()));
    }

    private Path startToGarden() { return Paths.line(start, gardenEnd).linear(start, gardenEnd); }
    private Path shootToPollen() { return Paths.curve(gardenEnd, pollenControl, pollenEnd).linear(gardenEnd, pollenEnd); }
    private Path pollenToShoot() { return Paths.curve(pollenEnd, returnControl, returnEnd).linear(pollenEnd, returnEnd); }
    private Path park() { return Paths.curve(returnEnd, parkControl, parkEnd).linear(returnEnd, parkEnd); }
}
