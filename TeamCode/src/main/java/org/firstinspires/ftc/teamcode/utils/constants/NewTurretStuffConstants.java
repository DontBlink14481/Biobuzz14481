package org.firstinspires.ftc.teamcode.utils.constants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class NewTurretStuffConstants {
    public static double ticksToDeg = 360.0 * 18 / (4096.0 * 103);
    public static double switchDeg = 22.040920813106798;
    public static double encoderSign = 1;

    public static double kP = 0.5;
    public static double kI = 0;
    public static double kD = 0.03;
    public static double kF = 0.4;              // push that breaks the turret free while it's stopped
    public static double kS = 0.34973386238265747, kV = 0.054151392489397675;      // kS: push while it's moving, kV: power per rad/s ("Motor Turret 3 Feedforward")
    public static double movingDegPerSec = 15;   // slower than this counts as stopped

    public static double crMaxPower = 1;

    public static double homePower = 0;
    public static double homeTimeoutMs = 8000;
    public static boolean noLimit = false;
}
