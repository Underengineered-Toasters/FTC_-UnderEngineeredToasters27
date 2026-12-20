package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.ivy.groups.Groups.sequential;

@Autonomous(name = "AutonomousFour", group = "Autonomous")
public class AutonomousFour extends PedroAutonomousBase {
    private final PoseFactory poses = PoseFactory.degrees();

    private final Pose start = poses.of(55.8889, 10.2579, 90);
    private final Pose path1End = poses.of(55.9804, 9.5884, 90);
    private final Pose point2Start = poses.of(55.9804, 9.5884, 90);
    private final Pose point2End = poses.of(10.8514, 9.1855, 0);
    private final Pose point2Control = poses.of(33.5212, 11.9534, 0);
    private final Pose point3Start = poses.of(10.8514, 9.1855, 0);
    private final Pose point3End = poses.of(14.6667, 46.6945, 0);
    private final Pose point3Control = poses.of(22.6946, 29.4427, 0);
    private final Pose point4Start = poses.of(14.6667, 46.6945, 0);
    private final Pose point4End = poses.of(30.9471, 103.2861, 0);
    private final Pose point5Start = poses.of(30.9471, 103.2861, 0);
    private final Pose point5End = poses.of(9.7322, 96.8849, 0);

    @Override protected AutoAim.Alliance alliance() { return AutoAim.Alliance.RED; }
    @Override protected Pose startPose() { return start; }

    @Override protected Command autoRoutine() {
        return sequential(drive(path1()), drive(path2()), drive(path3()), drive(path4()), drive(path5()));
    }

    private Path path1() { return Paths.line(start, path1End).linear(start, path1End); }
    private Path path2() { return Paths.curve(point2Start, point2Control, point2End).linear(point2Start, point2End); }
    private Path path3() { return Paths.curve(point3Start, point3Control, point3End).linear(point3Start, point3End); }
    private Path path4() { return Paths.line(point4Start, point4End).linear(point4Start, point4End); }
    private Path path5() { return Paths.line(point5Start, point5End).linear(point5Start, point5End); }
}
