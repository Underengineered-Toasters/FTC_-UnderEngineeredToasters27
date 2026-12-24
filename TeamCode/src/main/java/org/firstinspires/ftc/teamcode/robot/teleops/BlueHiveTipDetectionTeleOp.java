package org.firstinspires.ftc.teamcode.robot.teleops;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Blue Hive Tip Detection", group = "TeleOp")
public class BlueHiveTipDetectionTeleOp extends HiveTipDetectionTeleOpBase {
    @Override protected int[] audienceTagIds() { return AprilTagVision.BLUE_TAGS_PRIMARY; }
    @Override protected int[] scoringTagIds() { return AprilTagVision.BLUE_TAGS_SECONDARY; }
    @Override protected double hiveX() { return HiveTurretAim.BLUE_HIVE_X; }
    @Override protected String allianceName() { return "Blue"; }
}
