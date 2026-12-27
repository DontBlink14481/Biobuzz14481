package org.firstinspires.ftc.teamcode.utils.constants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class ShooterConstants {
    public static double restingRPM = 3000;
    public static double maxRPM = 6000;
    public static double rpmTolerance = 50;
    public static double rpmOverTolerance = 150;
    public static double brakePower = 0.2, brakeAboveRpm = 100;
    public static double kF = 0;
    public static double spinUpTimeout = 1000;
    public static double ticksPerRev = 28;

    public static double hoodMin = 0.44, hoodMax = 0.66;
    public static double hoodMinDeg = 63, hoodMaxDeg = 70;
    public static double pollenPos1 = 0.23, nectarPos1 = 0.33;
    public static double pollenPos2 = 0.63, nectarPos2 = 0.73;
    public static double goalHeightInches = 59.55;
    public static double targetRPM = 0;
    public static double pollenAngle = 70.49;
    public static double pollenAimDepth = 4;
    public static double nectarRpmOffset = 150;
    public static boolean useCalculator = true;
    public static double fixedRPM = 3190, fixedHood = 0.60;

}