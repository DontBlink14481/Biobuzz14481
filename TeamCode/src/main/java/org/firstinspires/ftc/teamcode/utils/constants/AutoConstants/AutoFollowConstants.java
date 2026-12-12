package org.firstinspires.ftc.teamcode.utils.constants.AutoConstants;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.config.Modifier;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.utils.constants.DayOfMeetBooleans;

@Config
public class AutoFollowConstants {
    public static long pathTimeoutMs = 2000, longPathTimeoutMs = 100000, cornerTimeoutMs = 1500;
    public static long flowerIntakeMs = 1250;
    public static long shotWaitMs = 0, firstShotWaitMs = 2000;
    public static double longPathBrakeAggression = 0.8;
    public static double longerPathBrakeAggression = 0.6;
    public static double endVelocity = 2, endTranslational = 1, endHeadingDeg = 3, endTimeoutMs = 500;

    public static long stopBeforeEndMs = 750;

    private static final double defaultEndVelocity = Constants.foresightConfig.velocityConstraint.get();
    private static final double defaultEndTranslational = Constants.foresightConfig.translationalConstraint.get();
    private static final double defaultEndHeading = Constants.foresightConfig.headingConstraint.get();
    private static final double defaultEndTimeoutMs = Constants.foresightConfig.timeoutConstraint.get();

    public static Modifier longPathBraking() {
        return Constants.foresightConfig.brakeAggression.at(longPathBrakeAggression);
    }

    public static Modifier longerPathBraking() {
        return Constants.foresightConfig.brakeAggression.at(longerPathBrakeAggression);
    }

    public static void applyEndConstraints(boolean shotPath) {
        ForesightConfig config = Constants.foresightConfig;
        boolean on = shotPath && DayOfMeetBooleans.endVelocityConstraint;
        config.velocityConstraint.set(on ? Math.max(endVelocity, 0.01) : defaultEndVelocity);
        config.translationalConstraint.set(on ? Math.max(endTranslational, 0.01) : defaultEndTranslational);
        config.headingConstraint.set(on ? Math.toRadians(Math.max(endHeadingDeg, 0.01)) : defaultEndHeading);
        config.timeoutConstraint.set(on ? Math.max(endTimeoutMs, 0) : defaultEndTimeoutMs);
    }
}
