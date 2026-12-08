package org.firstinspires.ftc.teamcode.utils.constants;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.utils.DashPose;

@Config
public class RobotConstants {
    public static double robotWidth = 13.5;
    public static double robotLength = 13.5;

    public static double voltage = 12;
    public static double nominalVoltage = 13;

    public static double pollenDiameter = 2.8;
    public static double nectarDiameter = 3.6;

    public static DashPose resetPose = new DashPose(6.75, 6.75, Math.toRadians(0));

    public static Pose rightGoal = new Pose(58, 55);
    public static Pose leftGoal = new Pose(58, 86.5);

    public static DashPose rightOpening = new DashPose(59, 54);
    public static DashPose leftOpening = new DashPose(59, 141.5-54);

    public static double goalWidth = 20; // inches
}
