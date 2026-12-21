package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

/** Blue Autonomous Two rotated 180 degrees about field center for the upper Red start. */
@Autonomous(name = "RedAutonomousTwo", group = "Autonomous")
public class RedAutonomousTwo extends PedroAutonomousBase {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(63.718, 134, 90);
    private final Pose point1 = poses.of(63.718, 129, 90);
    private final Pose point2 = poses.of(49.21, 129, 90);
    private final Pose point3 = poses.of(49.21, 131.2, 90);
    private final Pose point4 = poses.of(61.87, 59.54, 270);
    private final Pose point4Control = poses.of(79.46, 98.64, 270);
    private final Pose point5 = poses.of(12.88, 117.58, 270);
    private final Pose path5Control = poses.of(85.21, 127.36, 270);

    @Override protected AutoAim.Alliance alliance() { return AutoAim.Alliance.RED; }
    @Override protected Pose startPose() { return start; }

    @Override
    protected Command autoRoutine() {
        return sequential(
                waitMs(6000),
                drive(path1()),
                waitMs(4000),
                shoot(),
                intaking(path3()),
                waitMs(3000),
                shoot(),
                waitMs(4000),
                intaking(path4()),
                drive(path5()));
    }

    private Path path1() { return Paths.line(start, point1).linear(start, point1); }
    private Path path2() { return Paths.line(point1, point2).linear(point1, point2); }
    private Path path3() { return Paths.line(point2, point3).linear(point2, point3); }
    private Path path4() { return Paths.curve(point3, point4Control, point4).linear(point3, point4); }
    private Path path5() { return Paths.curve(point4, path5Control, point5).linear(point4, point5); }
}
