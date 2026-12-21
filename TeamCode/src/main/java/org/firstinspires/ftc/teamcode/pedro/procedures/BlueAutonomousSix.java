package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.ivy.groups.Groups.sequential;

@Autonomous(name = "BlueAutonomousSix", group = "Autonomous")
public class BlueAutonomousSix extends PedroAutonomousBase {
    private final PoseFactory poses = PoseFactory.degrees();

    private final Pose start = poses.of(80.5, 10.3, 270);
    private final Pose path1End = poses.of(94.1165, 13.0756, 270);
    private final Pose path1Control = poses.of(88.6263, 39.3449, 0);
    private final Pose point2Start = poses.of(94.1165, 13.0756, 270);
    private final Pose point2End = poses.of(88.0642, 111.4507, 270);
    private final Pose point2Control1 = poses.of(69.6813, 40.0788, 0);
    private final Pose point2Control2 = poses.of(74.4731, 101.3922, 0);
    private final Pose point3 = poses.of(82.4189, 125.454, 111.9561);
    private final Pose point4Start = poses.of(82.4189, 125.454, 111.9561);
    private final Pose point4End = poses.of(132.6212, 23.8786, 0);
    private final Pose point4Control1 = poses.of(62.2821, 2.2759, 0);
    private final Pose point4Control2 = poses.of(96.837, 41.8506, 0);

    @Override protected AutoAim.Alliance alliance() { return AutoAim.Alliance.BLUE; }
    @Override protected Pose startPose() { return start; }

    @Override protected Command autoRoutine() {
        return sequential(
                drive(path1()),
                drive(path2()),
                drive(path3()),
                drive(path4())
        );
    }

    private Path path1() {
        return Paths.curve(start, path1Control, path1End).linear(start, path1End);
    }

    private Path path2() {
        return Paths.curve(point2Start, point2Control1, point2Control2, point2End)
                .linear(point2Start, point2End);
    }

    private Path path3() {
        return Paths.line(point2End, point3).tangent();
    }

    private Path path4() {
        return Paths.curve(point4Start, point4Control1, point4Control2, point4End)
                .linear(point4Start, point4End);
    }
}
