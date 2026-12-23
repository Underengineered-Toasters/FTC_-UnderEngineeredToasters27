package org.firstinspires.ftc.teamcode.robot.teleops;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Blue Hive Tip Detection", group = "TeleOp")
public class BlueHiveTipDetectionTeleOp extends HiveTipDetectionTeleOpBase {
    @Override protected int[] allianceHiveTagIds() {
        int[] primary = AprilTagVision.BLUE_TAGS_PRIMARY;
        int[] secondary = AprilTagVision.BLUE_TAGS_SECONDARY;
        int[] allHiveTags = new int[primary.length + secondary.length];
        System.arraycopy(primary, 0, allHiveTags, 0, primary.length);
        System.arraycopy(secondary, 0, allHiveTags, primary.length, secondary.length);
        return allHiveTags;
    }

    @Override protected String allianceName() {
        return "Blue";
    }
}
