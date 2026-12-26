package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;

/** Blue Autonomous Two rotated 180 degrees about field center for the upper Red start. */
@Autonomous(name = "RedAutonomousTwo", group = "Autonomous")
public class RedAutonomousTwo extends PedroAutonomousBase {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(59.7179, 133.2, 90);
    private final Pose point1 = poses.of(67.718, 127, 90);
    private final Pose point2 = poses.of(46.92, 127, 90);
    private final Pose point3 = poses.of(46.92, 128.2, 90);
    private final Pose point4 = poses.of(64.08, 127.74, 270);
    private final Pose point4Control = poses.of(54.62, 121.05, 270);
    private final Pose point5 = poses.of(60.52, 33.26, 270);
    private final Pose point6 = poses.of(9.16, 116.23, 270);
    private final Pose point6Control = poses.of(75.2, 135.42, 270);

    @Override protected AutoAim.Alliance alliance() { return AutoAim.Alliance.RED; }
    @Override protected Pose startPose() { return start; }
    // The field rotation preserves the Blue routine's robot-relative turret zero.
    @Override protected double turretZeroOffsetDeg() { return 180.0; }

    @Override
    protected Command autoRoutine() {
        return sequential(
                instant(() -> mechanisms.holdTurretDeg(-9.98)),
                drive(path1()),
                waitMs(3000),
                shoot(4.0),
                instant(() -> mechanisms.resumeTurretTracking()),
                drive(path2()),
                intaking(path3(), 2.0),
                instant(() -> mechanisms.holdTurretDeg(-185.15)),
                drive(path4()),
                shoot(4.0),
                instant(() -> mechanisms.holdTurretDeg(0)),
                intaking(path5()),
                shoot(4.0),
                drive(path6()));
    }

    private Path path1() { return Paths.line(start, point1).linear(start, point1); }
    private Path path2() { return Paths.line(point1, point2).linear(point1, point2); }
    private Path path3() { return Paths.line(point2, point3).linear(point2, point3); }
    private Path path4() { return Paths.curve(point3, point4Control, point4).linear(point3, point4); }
    private Path path5() { return Paths.line(point4, point5).linear(point4, point5); }
    private Path path6() { return Paths.curve(point5, point6Control, point6).linear(point5, point6); }
}
