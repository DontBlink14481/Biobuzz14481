package org.firstinspires.ftc.teamcode.utils.constants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class NewTurretStuffConstants {
    public static double ticksToDeg = 360.0 * 18 / (4096.0 * 103);
    public static double switchDeg = 22.040920813106798;
    public static double encoderSign = 1;

    public static double kS = 0.25;
    public static double kStatic = 0.45;
    public static double kV = 0.2;
    public static double kA = 0;

    public static double velP = 0.4;
    public static double posGain = 6;
    public static double maxVel = 3;
    public static double maxAccel = 10;
    public static double frictionBlend = 0.2;
    public static double stuckSpeed = 0.05;
    public static double speedWindowMs = 100;
    public static double breakawayRamp = 4;

    public static double holdTolDeg = 0.5;
    public static double releaseTolDeg = 2;
    public static double refineMs = 300;
    public static double settleSpeed = 0.15;

    public static double rateFilterMs = 60;
    public static double rateDeadband = 0.08;

    public static double crMaxPower = 1;

    public static double homePower = 0;
    public static double homeTimeoutMs = 8000;
    public static boolean noLimit = false;
}
