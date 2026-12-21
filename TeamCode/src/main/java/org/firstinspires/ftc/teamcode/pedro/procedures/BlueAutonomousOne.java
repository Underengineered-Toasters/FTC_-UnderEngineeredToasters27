package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import static com.pedropathing.ivy.commands.Commands.waitMs;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.ivy.groups.Groups.sequential;

/** Paths transcribed from the Pedro planner export for Blue Auton 1. */
@Autonomous(name = "BlueAutonomousOne", group = "Autonomous")
public class BlueAutonomousOne extends PedroAutonomousBase {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(83.2821, 132, 0);
    private final Pose point1 = poses.of(83.2821, 130, 0);
    private final Pose point2 = poses.of(132, 132, 0);
    private final Pose point2Control1 = poses.of(104.9053, 133.098, 0);
    private final Pose point3 = poses.of(126, 126, 0);
    private final Pose point4 = poses.of(125.9449, 94.0488, 0);
    private final Pose point5 = poses.of(128.7, 94.05, 0);
    private final Pose point6 = poses.of(110.0331, 20.3941, 0);
    private final Pose point7 = poses.of(131.5864, 44.3546, 0);


    @Override protected AutoAim.Alliance alliance() { return AutoAim.Alliance.BLUE; }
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
