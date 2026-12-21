package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

/** Blue Autonomous One rotated 180 degrees around field center for the lower Red start. */
@Autonomous(name = "RedAutonomousOne", group = "Autonomous")
public class RedAutonomousOne extends PedroAutonomousBase {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(60.7179, 12, 180);
    private final Pose point1 = poses.of(60.7179, 14, 180);
    private final Pose point2 = poses.of(12, 12, 180);
    private final Pose point2Control1 = poses.of(39.0947, 10.902, 180);
    private final Pose point3 = poses.of(18, 18, 180);
    private final Pose point4 = poses.of(18.0551, 49.9512, 180);
    private final Pose point5 = poses.of(15.3, 49.95, 180);
    private final Pose point6 = poses.of(33.9669, 123.6059, 180);
    private final Pose point7 = poses.of(12.4136, 100.6454, 180);

    @Override protected AutoAim.Alliance alliance() { return AutoAim.Alliance.RED; }
    @Override protected Pose startPose() { return start; }

    @Override
    protected Command autoRoutine() {
        return sequential(
                drive(path1()),
                waitMs(4000),
                shoot(),
                intaking(path2()),
                waitMs(4000),
                drive(path3()),
                shoot(),
                waitMs(4000),
                drive(path4()),
                intaking(path5()),
                waitMs(3000),
                drive(path6()),
                waitMs(4000),
                shoot(),
                drive(path7()));
    }

    // Pedro's default last 2.5% leaves only 0.05 in on the two-inch opening strafe.
    private Path shortLine(Pose from, Pose to) {
        double endFraction = Math.min(0.10, 0.20 / from.distance(to));
        return Paths.line(from, to).linear(from, to).with(
                Constants.foresightConfig.parametricTConstraint.at(endFraction));
    }

    private Path path1() { return shortLine(start, point1); }
    private Path path2() { return Paths.curve(point1, point2Control1, point2).linear(point1, point2); }
    private Path path3() { return Paths.line(point2, point3).linear(point2, point3); }
    private Path path4() { return Paths.line(point3, point4).linear(point3, point4); }
    private Path path5() { return shortLine(point4, point5); }
    private Path path6() { return Paths.line(point5, point6).linear(point5, point6); }
    private Path path7() { return Paths.line(point6, point7).linear(point6, point7); }
}
