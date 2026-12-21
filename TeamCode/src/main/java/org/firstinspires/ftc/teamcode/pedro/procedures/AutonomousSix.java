package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.ivy.groups.Groups.sequential;

@Autonomous(name = "AutonomousSix", group = "Autonomous")
public class AutonomousSix extends PedroAutonomousBase {
    private final PoseFactory poses = PoseFactory.degrees();

    private final Pose start = poses.of(80.5, 10.3, 270);
    private final Pose path1End = poses.of(94.1165, 13.0756, 270);
    private final Pose path1Control = poses.of(88.6263, 39.3449, 0);
    private final Pose point2Start = poses.of(94.1165, 13.0756, 270);
    private final Pose point2End = poses.of(94.3698, 32.5866, 270);
    private final Pose point3Start = poses.of(94.3698, 32.5866, 270);
    private final Pose point3End = poses.of(124.3251, 32.6763, 270);

    @Override protected AutoAim.Alliance alliance() { return AutoAim.Alliance.RED; }
    @Override protected Pose startPose() { return start; }

    @Override protected Command autoRoutine() {
        return sequential(drive(path1()), drive(path2()), drive(path3()));
    }

    private Path path1() { return Paths.curve(start, path1Control, path1End).linear(start, path1End); }
    private Path path2() { return Paths.line(point2Start, point2End).linear(point2Start, point2End); }
    private Path path3() { return Paths.line(point3Start, point3End).linear(point3Start, point3End); }
}
