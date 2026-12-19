package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

/** Select one drive-only check during INIT. The D-pad has no effect after START. */
@Autonomous(name = "Pedro Drive Test", group = "Calibration")
public class PedroDriveTest extends PedroAutonomousBase {
    private static final double TEST_DISTANCE_INCHES = 20.0;
    private static final double TURN_DEGREES = 90.0;
    private static final double MAX_TURN_POWER = 0.33;

    private enum DriveTest { FORWARD, STRAFE_RIGHT, TURN_LEFT }
    private DriveTest driveTest = DriveTest.FORWARD;

    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(83.2821, 127.4863, 0);

    @Override protected AutoAim.Alliance alliance() { return AutoAim.Alliance.BLUE; }
    @Override protected Pose startPose() { return start; }
    @Override protected boolean driveOnly() { return true; }

    @Override
    protected void onDriveOnlyInit() {
        if (gamepad1.dpad_up) {
            driveTest = DriveTest.FORWARD;
        } else if (gamepad1.dpad_right) {
            driveTest = DriveTest.STRAFE_RIGHT;
        } else if (gamepad1.dpad_left) {
            driveTest = DriveTest.TURN_LEFT;
        }
        telemetry.addLine("Gamepad 1 D-pad: UP forward 20 in | RIGHT strafe 20 in | LEFT turn 90° CCW");
        telemetry.addData("Selected test", driveTest);
    }

    @Override
    protected Command autoRoutine() {
        telemetry.addData("Drive test", driveTest).setRetained(true);
        addDriveDiagnostics();
        ElapsedTime testTime = new ElapsedTime();
        Command motion = driveTest == DriveTest.TURN_LEFT ? turnTest() : lineTest();
        return sequential(
                race(motion, waitUntil(() -> testOffCourse(testTime.seconds())), waitMs(4000)),
                instant(follower::stop)
        );
    }

    private void addDriveDiagnostics() {
        Mecanum drive = (Mecanum) follower.drivetrain;
        telemetry.addData("Pedro FL", "%.6f", () -> drive.wheelPowers[0]);
        telemetry.addData("Pedro FR", "%.6f", () -> drive.wheelPowers[1]);
        telemetry.addData("Pedro BL", "%.6f", () -> drive.wheelPowers[2]);
        telemetry.addData("Pedro BR", "%.6f", () -> drive.wheelPowers[3]);
        for (String name : Constants.DRIVE_MOTOR_NAMES) {
            DcMotor motor = hardwareMap.get(DcMotor.class, name);
            telemetry.addData(name, "%.4f", motor::getPower);
        }
    }

    private Command lineTest() {
        Pose target = driveTest == DriveTest.STRAFE_RIGHT
                ? poses.of(start.x(), start.y() - TEST_DISTANCE_INCHES, 0)
                : poses.of(start.x() + TEST_DISTANCE_INCHES, start.y(), 0);
        telemetry.addData("Target error (in)", "%.2f", () -> follower.pose().distance(target));
        return drive(Paths.line(start, target).constant(start));
    }

    private Command turnTest() {
        telemetry.addData("Turn error (deg)", "%.1f", () -> TURN_DEGREES - turnedDegrees());
        return Command.build()
                .setStart(this::updateTurn)
                .setExecute(this::updateTurn)
                .setDone(() -> turnedDegrees() >= TURN_DEGREES - 2.0)
                .setEnd(reason -> {
                    follower.stop();
                    follower.drivetrain.stop();
                });
    }

    private double turnedDegrees() {
        return AngleUnit.normalizeDegrees(Math.toDegrees(follower.pose().heading() - start.heading()));
    }

    private void updateTurn() {
        // Taper over the final 20 degrees while keeping enough power to turn.
        double remaining = TURN_DEGREES - turnedDegrees();
        double power = Math.max(0.12, MAX_TURN_POWER * Math.min(1.0, remaining / 20.0));
        follower.manual(0, 0, power);
    }

    private boolean testOffCourse(double seconds) {
        Pose pose = follower.pose();
        double dx = pose.x() - start.x();
        double dy = pose.y() - start.y();
        double angle = turnedDegrees();
        if (driveTest == DriveTest.TURN_LEFT) {
            if (angle < -5.0 || Math.hypot(dx, dy) > 2.0 || (seconds >= 1.0 && angle < 5.0)) {
                telemetry.addData("Turn stopped", "%.1f deg, drift %.1f in", angle, Math.hypot(dx, dy))
                        .setRetained(true);
                return true;
            }
            return false;
        }

        // At the zero-degree start, forward is +X and right is -Y.
        boolean strafe = driveTest == DriveTest.STRAFE_RIGHT;
        double progress = strafe ? -dy : dx;
        double drift = strafe ? dx : dy;
        if (progress < -1.0 || Math.abs(drift) > 2.0 || Math.abs(angle) > 15.0) {
            telemetry.addData("Drive test stopped", "Off course: X %.1f, Y %.1f in, turn %.1f deg",
                    dx, dy, angle).setRetained(true);
            return true;
        }
        if (seconds >= 1.0 && progress < 1.0) {
            telemetry.addData("Drive test stopped", "Less than 1 inch of progress in 1 s")
                    .setRetained(true);
            return true;
        }
        return false;
    }
}
