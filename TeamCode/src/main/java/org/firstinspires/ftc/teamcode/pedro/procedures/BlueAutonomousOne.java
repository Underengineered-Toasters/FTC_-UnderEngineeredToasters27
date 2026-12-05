package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/** Paths transcribed from the Pedro planner export for Blue Auton 1. */
@Autonomous(name = "BlueAutonomousOne", group = "Autonomous")
public class BlueAutonomousOne extends PedroAutonomousBase {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(83.2821, 127.4863, 0);
    private final Pose point1 = poses.of(103.2821, 127.4863, 0);
    private final Pose point1Control = poses.of(83.7056, 126.0221, 0);
    private final Pose point2 = poses.of(124.3591, 125.7561, 90);
    private final Pose point3 = poses.of(122.9442, 123.0714, 90);
    private final Pose point4 = poses.of(130.1827, 46.5095, 90);
    private final Pose point4Control = poses.of(114.7108, 80.1833, 0);

    /** Bring-up mode: test the drive and Pinpoint on a straight line with mechanisms disabled. */
    private static final boolean FIRST_PATH_ONLY = true;

    @Override protected AutoAim.Alliance alliance() { return AutoAim.Alliance.BLUE; }
    @Override protected Pose startPose() { return start; }
    @Override protected boolean driveOnly() { return FIRST_PATH_ONLY; }
    @Override protected Command autoRoutine() {
        if (FIRST_PATH_ONLY) {
            Path testPath = Paths.line(start, point1).constant(start);
            return sequential(race(follow(follower, testPath), waitMs(4000)), instant(follower::stop));
        }
        return sequential(
                follow(follower, path1())); //shoot(),
                //intaking(path2()),
                //follow(follower, path3()), shoot(),
                //follow(follower, path4()));
    }
    private Path path1() { return Paths.curve(start, point1Control, point1).linear(start, point1); }
    private Path path2() { return Paths.line(point1, point2).linear(point1, point2); }
    private Path path3() { return Paths.line(point2, point3).linear(point2, point3); }
    private Path path4() { return Paths.curve(point3, point4Control, point4).linear(point3, point4); }
}
