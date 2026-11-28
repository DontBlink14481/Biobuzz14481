package org.firstinspires.ftc.teamcode.utils.constants.AutoConstants;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.utils.DashPose;

@Config
public class SidPoses {

    public static DashPose start = new DashPose(40, 16.9, 180);
    public static DashPose measuredStart = new DashPose(40, 16.9, 180);

    public static DashPose point1 = new DashPose(7, 5.4, 180);
//    public static DashPose point1Control1 = new DashPose(40, 14.9);
//    public static DashPose point1Control2 = new DashPose(15.5, 3.06);
    public static double point1TurnFrom = 180, point1TurnMid = 205, point1TurnTo = 180;

    public static DashPose point2 = new DashPose(48, 117.9, 90);
    public static DashPose point2Control1 = new DashPose(24, 7.65);
    public static DashPose point2Control2 = new DashPose(48, 110.9);
    public static double point2TurnFrom = 180, point2TurnTo = 90;
    public static DashPose point3 = new DashPose(48, 127.9, 90);

    public static DashPose point4 = new DashPose(48, 117.9, 90);

    public static DashPose point5 = new DashPose(28, 132.9, 180);
    public static DashPose point5Control1 = new DashPose(48, 132.9);

    public static DashPose point6 = new DashPose(36, 14.9, 90);
    public static double point6TurnFrom = 180;

    public static DashPose point7 = new DashPose(12, 48.9, 180);
    public static DashPose point7Control1 = new DashPose(28, 48.9);

    public static DashPose point8 = new DashPose(36, 14.9, 90);
    public static DashPose point8Control1 = new DashPose(30, 46.9);

    public static DashPose point9 = new DashPose(15, 92.9, 104.9951);

    public static Pose routePose(DashPose point) {
        return routePose(point, point.headingDeg);
    }

    public static Pose routePose(DashPose point, double headingDeg) {
        return new Pose(
                point.x + (measuredStart.x - start.x),
                point.y + (measuredStart.y - start.y),
                Math.toRadians(headingDeg)
        );
    }
}
