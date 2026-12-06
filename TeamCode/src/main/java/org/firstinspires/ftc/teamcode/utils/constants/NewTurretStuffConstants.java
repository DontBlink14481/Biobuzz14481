package org.firstinspires.ftc.teamcode.utils.constants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class NewTurretStuffConstants {
    public static double ticksToDeg = 360.0 * 18 / (4096.0 * 103);
    public static double switchDeg = 26.7;
    public static double encoderSign = 1;

    public static double kP = 0.4;
    public static double kI = 0;
    public static double kD = 0.03;
    public static double kF = 0.3;
    public static double closeKP = 0.15, closeKI = 0, closeKD = 0.01;
    public static double closeRangeDeg = 5;
    public static boolean kFByAngle = false;
    public static double[] kFAngleDeg = {-90, -45, 0, 45, 90};
    public static double[] kFLeftByAngle = {0.162, 0.162, 0.162, 0.162, 0.162};
    public static double[] kFRightByAngle = {0.162, 0.162, 0.162, 0.162, 0.162};

    public static double crMaxPower = 1;

    public static double homePower = 0.60;
    public static double homeTimeoutMs = 8000;
    public static boolean noLimit = false;
}
