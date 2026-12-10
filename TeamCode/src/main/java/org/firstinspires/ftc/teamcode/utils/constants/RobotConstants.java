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

    public static DashPose resetPose = new DashPose(70.75, 70.75, 0);
    public static DashPose centerPose = new DashPose(70.75, 70.75, 0);
    public static DashPose startPose = new DashPose(59, 6.75, 90);

    public static Pose rightGoal = new Pose(59, 70.75 - 15.8);
    public static Pose leftGoal = new Pose(59, 70.75 + 15.8);

    public static DashPose redTurretRight = new DashPose(59, 70.75 - 19.75);
    public static DashPose redTurretLeft = new DashPose(59, 70.75 + 19.75);
    public static DashPose blueTurretRight = new DashPose(59, 70.75 - 19.75);
    public static DashPose blueTurretLeft = new DashPose(58, 70.75 + 19.75);

    public static double goalWidth = 20; // inches
}
