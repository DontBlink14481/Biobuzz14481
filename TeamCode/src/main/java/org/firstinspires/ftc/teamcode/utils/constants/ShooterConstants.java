package org.firstinspires.ftc.teamcode.utils.constants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class ShooterConstants {
    public static double restingRPM = 2900;
    public static double maxRPM = 6000;
    public static double rpmTolerance = 100;
    public static double brakePower = 0.2, brakeAboveRpm = 100;
    public static double kF = 0;
    public static double spinUpTimeout = 1000;
    public static double ticksPerRev = 28;

    public static double hoodMin = 0.6, hoodMax = 0.71;
    public static double hoodMinDeg = 63, hoodMaxDeg = 70;
    public static double arrivalDeg = 0, minArrivalDeg = -20;
    public static double pollenPos = 0.4, nectarPos = 0.72;
    public static double goalHeightInches = 59.55;
    public static double shooterHeightInches = 10.9;
    public static double targetRPM = 0;
    public static double speedPerRPM = 0.076;
    public static double hoodScalar = 0.72;
    public static double distanceOffset = -1.25;
    public static double pollenAimDepth = 4;
    public static double nectarRpmOffset = 0; // raise if single nectar shots land short
    public static boolean useCalculator = true;
    public static double fixedRPM = 3190, fixedHood = 0.60;

}