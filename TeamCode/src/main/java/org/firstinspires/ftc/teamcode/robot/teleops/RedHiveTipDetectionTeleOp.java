package org.firstinspires.ftc.teamcode.robot.teleops;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Red Hive Tip Detection", group = "TeleOp")
public class RedHiveTipDetectionTeleOp extends HiveTipDetectionTeleOpBase {
    @Override protected int[] allianceHiveTagIds() {
        int[] primary = AprilTagVision.RED_TAGS_PRIMARY;
        int[] secondary = AprilTagVision.RED_TAGS_SECONDARY;
        int[] allHiveTags = new int[primary.length + secondary.length];
        System.arraycopy(primary, 0, allHiveTags, 0, primary.length);
        System.arraycopy(secondary, 0, allHiveTags, primary.length, secondary.length);
        return allHiveTags;
    }

    @Override protected String allianceName() {
        return "Red";
    }
}
