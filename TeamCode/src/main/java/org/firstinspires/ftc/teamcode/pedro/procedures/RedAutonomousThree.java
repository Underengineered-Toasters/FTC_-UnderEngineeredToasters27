package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

/** Blue Autonomous Three rotated 180 degrees around the field center for Red. */
@Autonomous(name = "RedAutonomousThree", group = "Autonomous")
public class RedAutonomousThree extends PedroAutonomousBase {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(63.718, 134, 90);
    private final Pose point1 = poses.of(63.718, 129, 90);
    private final Pose point2 = poses.of(49.21, 129, 90);
    private final Pose point3 = poses.of(49.21, 129.2, 90);
    private final Pose point4 = poses.of(64.08, 127.74, 90);
    private final Pose point5 = poses.of(63.48, 47.95, 270);
    private final Pose point6 = poses.of(36.91, 24.17, 270);
    private final Pose point6Control = poses.of(64.53, 28.98, 270);
    private final Pose point7 = poses.of(12.48, 120.09, 270);

    @Override protected AutoAim.Alliance alliance() { return AutoAim.Alliance.RED; }
    @Override protected Pose startPose() { return start; }

    @Override
    protected Command autoRoutine() {
        return sequential(
                waitMs(6000),
                drive(path1()),
                waitMs(4000),
                shoot(),
                drive(path2()),
                intaking(path3()),
                waitMs(3000),
                drive(path4()),
                shoot(),
                waitMs(4000),
                intaking(path5()),
                drive(path6()),
                waitMs(4000),
                shoot(),
                drive(path7()));
    }

    private Path path1() { return Paths.line(start, point1).linear(start, point1); }
    private Path path2() { return Paths.line(point1, point2).linear(point1, point2); }
    private Path path3() { return Paths.line(point2, point3).linear(point2, point3); }
    private Path path4() { return Paths.line(point3, point4).linear(point3, point4); }
    private Path path5() { return Paths.line(point4, point5).linear(point4, point5); }
    private Path path6() { return Paths.curve(point5, point6Control, point6).linear(point5, point6); }
    private Path path7() { return Paths.line(point6, point7).linear(point6, point7); }
}
