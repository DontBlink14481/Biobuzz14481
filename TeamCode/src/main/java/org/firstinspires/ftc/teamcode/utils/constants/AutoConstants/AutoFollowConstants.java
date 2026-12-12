package org.firstinspires.ftc.teamcode.utils.constants.AutoConstants;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.config.Modifier;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
public class AutoFollowConstants {
    public static long pathTimeoutMs = 2000, longPathTimeoutMs = 100000, cornerTimeoutMs = 2000;
    public static long flowerIntakeMs = 1250;
    public static long shotWaitMs = 0, firstShotWaitMs = 2000;
    public static double longPathBrakeAggression = 0.8;
    public static double longerPathBrakeAggression = 0.6;

    public static Modifier longPathBraking() {
        return Constants.foresightConfig.brakeAggression.at(longPathBrakeAggression);
    }

    public static Modifier longerPathBraking() {
        return Constants.foresightConfig.brakeAggression.at(longerPathBrakeAggression);
    }
}
