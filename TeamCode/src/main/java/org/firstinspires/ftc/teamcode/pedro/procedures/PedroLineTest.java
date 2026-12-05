package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/**
 * Localization/follower sanity check: drive 24 in forward, pause, then come back, holding
 * heading 0. Needs about 3 ft of clear floor in front of the robot. If the robot shakes, spins
 * or runs away here, the problem is odometry signs or follower tuning, not the competition paths.
 */
@Autonomous(name = "Pedro Line Test (24 in)", group = "Calibration")
public class PedroLineTest extends PedroAutonomousBase {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(0, 0, 0);
    private final Pose forward = poses.of(24, 0, 0);

    @Override protected AutoAim.Alliance alliance() { return AutoAim.Alliance.RED; }
    @Override protected Pose startPose() { return start; }
    @Override protected Command autoRoutine() {
        return sequential(
                follow(follower, Paths.line(start, forward).constant(start)),
                waitMs(1000),
                follow(follower, Paths.line(forward, start).constant(start)));
    }
}
