package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
//import com.pedropathing.tuning.autotune.Procedure;
//import com.pedropathing.tuning.autotune.Tuner;
import com.qualcomm.robotcore.hardware.HardwareMap;

/*
import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

import java.util.function.Function;
import java.util.function.Supplier;

public class Tuning {
    // Tuners go here
    @Tuner
    public static Procedure mecanumTuner() {

        return new MecanumTuner();
    }
    @Tuner
    public static Procedure pinpointTuner() {

        return new PinpointTuner();
    }

    // Run this after the Pinpoint Tuner: it fills in Constants.foresightConfig.
    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(localizer(), drivetrain());
    }

    // Verifies localization/odometry plus the follower before you trust a path.
    @Tuner
    public static Procedure tests() {

        return new Tests(drivetrain(), localizer(), algorithm());
    }

    private static Function<HardwareMap, Drivetrain> drivetrain() {
        return h -> new Mecanum(h, Constants.drivetrainConfig);
    }

    private static Function<HardwareMap, Localizer> localizer() {
        return h -> new PinpointLocalizer(h, Constants.localizerConfig);
    }

    private static Supplier<Algorithm> algorithm() {
        return () -> new Foresight(Constants.foresightConfig);
    }
}
*/
