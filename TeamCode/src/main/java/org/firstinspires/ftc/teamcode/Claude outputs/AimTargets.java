package org.firstinspires.ftc.teamcode.utils.constants;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;

@Config
public class AimTargets {
    public static double redScoringX = 0, redScoringY = 0;
    public static double redAudienceX = 0, redAudienceY = 0;
    public static double blueScoringX = 0, blueScoringY = 0;
    public static double blueAudienceX = 0, blueAudienceY = 0;

    public static double midY = 72, switchMargin = 2;

    private static boolean audienceSide = false;

    public static Pose target(boolean blue, Pose robotPose) {
        if (robotPose.y() < midY - switchMargin) audienceSide = true;
        else if (robotPose.y() > midY + switchMargin) audienceSide = false;

        if (blue) {
            Pose stored = audienceSide ? new Pose(blueAudienceX, blueAudienceY) : new Pose(blueScoringX, blueScoringY);
            return mirror(stored);
        }
        return audienceSide ? new Pose(redAudienceX, redAudienceY) : new Pose(redScoringX, redScoringY);
    }

    public static boolean onAudienceSide() {
        return audienceSide;
    }

    private static Pose mirror(Pose pose) {
        return new Pose(144 - pose.x(), pose.y());
    }
}
