package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;

public class Position_Storage {
    public static Pose pos = new Pose(70.5, 9, Math.toRadians(-90));

    public static enum AllianceColor {
        RED,
        BLUE

    }
    public static AllianceColor storeColor = AllianceColor.RED;

}
