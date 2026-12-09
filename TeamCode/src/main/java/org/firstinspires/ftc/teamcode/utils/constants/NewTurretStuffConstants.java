package org.firstinspires.ftc.teamcode.utils.constants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class NewTurretStuffConstants {
    public static double ticksToDeg = 360.0 * 18 / (4096.0 * 103);
    public static double switchDeg = 22.040920813106798;
    public static double encoderSign = 1;

    public static double kP = 0.6;
    public static double kI = 0;
    public static double kD = 0;
    public static double kF = 0.4;
    public static double kS = 0.34973386238265747, kV = 0.2;
    public static double movingDegPerSec = 0;
    public static double crMaxPower = 1;

    public static double homePower = 0;
    public static double homeTimeoutMs = 8000;
    public static boolean noLimit = false;
}
