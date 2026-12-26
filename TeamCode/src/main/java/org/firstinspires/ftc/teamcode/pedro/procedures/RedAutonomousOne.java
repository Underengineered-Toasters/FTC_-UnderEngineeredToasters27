package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;

/** Blue Autonomous One rotated 180 degrees around field center for the lower Red start. */
@Autonomous(name = "RedAutonomousOne", group = "Autonomous")
public class RedAutonomousOne extends PedroAutonomousBase {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(60.7179, 7, 180);
    private final Pose point1 = poses.of(60.7179, 11.2, 180);
    private final Pose point2 = poses.of(12, 7, 180);
    private final Pose point3 = poses.of(18, 18, 180);
    private final Pose point4 = poses.of(17.36, 46.77, 180);
    private final Pose point5 = poses.of(14.19, 46.77, 180);
    private final Pose point6 = poses.of(33.9669, 123.6059, 180);
    private final Pose point7 = poses.of(8.39, 97.22, 180);

    @Override protected AutoAim.Alliance alliance() { return AutoAim.Alliance.RED; }
    @Override protected Pose startPose() { return start; }
    // The field rotation preserves the Blue routine's robot-relative turret zero.
    @Override protected double turretZeroOffsetDeg() { return -90.0; }

    @Override
    protected Command autoRoutine() {
        return sequential(
                instant(() -> mechanisms.holdTurretDeg(0.0)),
                drive(shoot1()),
                shoot(4.0),
                intaking(intake1(), 1.5),
                // Clockwise from the encoder zero set at INIT, not from the robot heading.
                instant(() -> mechanisms.holdTurretDeg(-47.07)),
                drive(shoot2()),
                shoot(4.0),
                instant(() -> mechanisms.resumeTurretTracking()),
                drive(path4()),
                intaking(intake2(), 2.0),
                instant(() -> mechanisms.holdTurretDeg(-143.31)),
                drive(shoot3()),
                shoot(4.0),
                instant(() -> mechanisms.holdTurretDeg(90)),
                drive(park()));
    }

    // The first two shooting approaches can settle just short of their targets.
    private Path shootingApproach(Pose from, Pose to) {
        double endFraction = 0.75 / from.distance(to);
        return Paths.line(from, to).linear(from, to).with(
                Constants.foresightConfig.parametricTConstraint.at(endFraction));
    }

    // Limit the end window on short moves to 10% of the leg or 0.20 in, whichever is smaller.
    private Path shortLine(Pose from, Pose to) {
        double endFraction = Math.min(0.10, 0.20 / from.distance(to));
        return Paths.line(from, to).linear(from, to).with(
                Constants.foresightConfig.parametricTConstraint.at(endFraction));
    }

    private Path shoot1() { return shootingApproach(start, point1); }
    private Path intake1() { return Paths.line(point1, point2).linear(point1, point2); }
    private Path shoot2() { return shootingApproach(point2, point3); }
    private Path path4() { return Paths.line(point3, point4).linear(point3, point4); }
    private Path intake2() { return shortLine(point4, point5); }
    private Path shoot3() { return Paths.line(point5, point6).linear(point5, point6); }
    private Path park() { return Paths.line(point6, point7).linear(point6, point7); }
}
