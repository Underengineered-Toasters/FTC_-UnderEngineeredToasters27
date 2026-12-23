package org.firstinspires.ftc.teamcode.robot.teleops;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Red Hive Tip Detection", group = "TeleOp")
public class RedHiveTipDetectionTeleOp extends HiveTipDetectionTeleOpBase {
    @Override protected int[] audienceTagIds() { return AprilTagVision.RED_TAGS_SECONDARY; }
    @Override protected int[] scoringTagIds() { return AprilTagVision.RED_TAGS_PRIMARY; }
    @Override protected double hiveX() { return HiveTurretAim.RED_HIVE_X; }
    @Override protected String allianceName() { return "Red"; }
}
