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

/** Paths transcribed from the Pedro planner export for Blue Auton 1. */
@Autonomous(name = "BlueAutonomousFour", group = "Autonomous")
public class BlueAutonomousFour extends PedroAutonomousBase {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(83.2821, 134.8, 0);
    private final Pose point1 = poses.of(83.2821, 130, 0);
    private final Pose point2 = poses.of(132, 134.8, 0);
    private final Pose point3 = poses.of(126, 126, 0);
    private final Pose point4 = poses.of(126.64, 94.63, 0);
    private final Pose point5 = poses.of(129.81, 94.63, 0);
    private final Pose point6Control = poses.of(126.75, 74.43, 0);
    private final Pose point6 = poses.of(131.5864, 44.3546, 0);


    @Override protected AutoAim.Alliance alliance() { return AutoAim.Alliance.BLUE; }
    @Override protected int turretHomeBackoffTicks() { return -96; }
    @Override protected Pose startPose() { return start; }
    // At INIT the shooter points 90 degrees clockwise from robot forward.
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
                deployFlowerRamp(),
                drive(path4()),
                intaking(intake2(), 2.0),
                retractFlowerRamp(),
                instant(() -> mechanisms.holdTurretDeg(90)),
                drive(park()));
    }

    // Pedro's default last 2.5% leaves only 0.05 in on the two-inch opening strafe.
    private Path shortLine(Pose from, Pose to) {
        double endFraction = Math.min(0.10, 0.20 / from.distance(to));
        return Paths.line(from, to).linear(from, to).with(
                Constants.foresightConfig.parametricTConstraint.at(endFraction));
    }

    private Path shoot1() { return shortLine(start, point1); }
    private Path intake1() { return Paths.line(point1, point2).linear(point1, point2); }
    private Path shoot2() { return Paths.line(point2, point3).linear(point2, point3); }
    private Path path4() { return Paths.line(point3, point4).linear(point3, point4); }
    private Path intake2() { return shortLine(point4, point5); }
    private Path park() { return Paths.curve(point5, point6Control, point6).linear(point5, point6); }



}
