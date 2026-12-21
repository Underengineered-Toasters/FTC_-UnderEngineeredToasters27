package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

@Autonomous(name = "BlueAutonomousTwo", group = "Autonomous")
public class BlueAutonomousTwo extends PedroAutonomousBase {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(80.282 , 10, 270);
    private final Pose point1 = poses.of(80.282, 15, 270);
    private final Pose point2 = poses.of(94.79, 15, 270);
    private final Pose point3 = poses.of(94.79, 14.8, 270);
    private final Pose point4 = poses.of(82.13, 84.46, 90);
    private final Pose point4Control = poses.of(64.54, 45.36, 90);
    private final Pose point5 = poses.of(131.12, 26.42, 90);
    private final Pose path5Control = poses.of(58.79, 16.64, 90);

    @Override protected AutoAim.Alliance alliance() { return AutoAim.Alliance.BLUE; }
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
