package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;

@Autonomous(name = "BlueAutonomousTwo", group = "Autonomous")
public class BlueAutonomousTwo extends PedroAutonomousBase {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(82.282 , 8, 90);
    private final Pose point1 = poses.of(76.282, 19, 90);
    private final Pose point2 = poses.of(94.79, 19, 270);
    private final Pose point3 = poses.of(94.79, 15, 270);
    private final Pose point4 = poses.of(79.92, 16.26, 90);
    private final Pose point4Control = poses.of(89.38, 22.95, 90);
    private final Pose point5 = poses.of(83.48, 110.74, 90);
    private final Pose point6 = poses.of(134.84, 27.77, 90);
    private final Pose point6Control = poses.of(68.8, 8.58, 90);

    @Override protected AutoAim.Alliance alliance() { return AutoAim.Alliance.BLUE; }
    @Override protected Pose startPose() { return start; }

    @Override protected double turretZeroOffsetDeg() { return 0.0; }

    @Override
    protected Command autoRoutine() {
        return sequential(
                waitForBlueAudienceTag(),
                instant(() -> mechanisms.holdTurretDeg(-9.98)),
                drive(shoot1()),
                waitForBlueAudienceTag(),
                shoot(4.0),
                instant(() -> mechanisms.resumeTurretTracking()),
                deployFlowerRamp(),
                drive(path2()),
                intaking(intake1(), 2.0),
                retractFlowerRamp(),
                instant(() -> mechanisms.holdTurretDeg(-185.15)),
                drive(shoot2()),
                shoot(4.0),
                instant(() -> mechanisms.holdTurretDeg(0)),
                intaking(intake2_shoot3()),
                shoot(4.0),
                drive(path6()));
    }

    private Path shoot1() { return Paths.line(start, point1).linear(start, point1); }
    private Path path2() { return Paths.line(point1, point2).linear(point1, point2); }
    private Path intake1() { return Paths.line(point2, point3).linear(point2, point3); }
    private Path shoot2() { return Paths.curve(point3, point4Control, point4).linear(point3, point4); }
    private Path intake2_shoot3() { return Paths.line(point4, point5).linear(point4, point5); }
    private Path path6() { return Paths.curve(point5, point6Control, point6).linear(point5, point6); }

}
