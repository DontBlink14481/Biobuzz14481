package org.firstinspires.ftc.teamcode.utils.constants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class NewTurretStuffConstants {
    public static double ticksToDeg = 360.0 * 18 / (4096.0 * 103);
    public static double switchDeg = 22.040920813106798;
    public static double encoderSign = -1;

    public static double crMaxPower = 1;

    public static double homePower = 0;
    public static double homeTimeoutMs = 8000;
    public static boolean noLimit = false;
}
