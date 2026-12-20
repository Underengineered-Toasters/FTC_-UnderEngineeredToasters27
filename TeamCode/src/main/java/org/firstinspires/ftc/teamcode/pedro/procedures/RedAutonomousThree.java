package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.ivy.groups.Groups.sequential;

@Autonomous(name = "RedAutonomousThree", group = "Autonomous")
public class RedAutonomousThree extends PedroAutonomousBase {


    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(55.8889, 10.2579, 90);
    private final Pose path1 = poseFactory.of(55.9804, 9.5884, 90);
    private final Pose point2Start = poseFactory.of(55.9804, 9.5884, 90);
    private final Pose point2 = poseFactory.of(10.8514, 9.1855, 0);
    private final Pose point2Control1 = poseFactory.of(33.5212, 11.9534, 0);
    private final Pose point3Start = poseFactory.of(10.8514, 9.1855, 0);
    private final Pose point3 = poseFactory.of(14.6667, 46.6945, 0);
    private final Pose point3Control1 = poseFactory.of(22.6946, 29.4427, 0);
    private final Pose point4Start = poseFactory.of(14.6667, 46.6945, 0);
    private final Pose point4 = poseFactory.of(11.5903, 92.0307, 0);

    @Override protected AutoAim.Alliance alliance() { return AutoAim.Alliance.RED; }
    @Override protected Pose startPose() { return start; }

    @Override
    protected Command autoRoutine() {
        return sequential(
                drive(path1()),
                drive(path2()),
                drive(path3()),
                drive(path4())
        );
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }
}
