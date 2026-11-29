package org.firstinspires.ftc.teamcode.utils.constants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class NewTurretStuffConstants {
    public static double ticksToDeg = 360.0 * 28 / (4096.0 * 103);
    public static double switchDeg = 26.7;
    public static double encoderSign = -1;

    public static double kP = 0.5;
    public static double kI = 0;
    public static double kD = 0;
    public static double kFLeft = 0.162, kFRight = 0.162;
    public static boolean kFByAngle = false;
    public static double[] kFAngleDeg = {-90, -45, 0, 45, 90};
    public static double[] kFLeftByAngle = {0.162, 0.162, 0.162, 0.162, 0.162};
    public static double[] kFRightByAngle = {0.162, 0.162, 0.162, 0.162, 0.162};

    public static double crMaxPower = 1;

    public static double homePower = 0.30;
    public static double homeTimeoutMs = 8000;
}
