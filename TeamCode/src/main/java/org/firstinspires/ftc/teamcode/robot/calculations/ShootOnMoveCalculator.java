package org.firstinspires.ftc.teamcode.robot.calculations;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.utils.constants.ShooterConstants;

@Config
public class ShootOnMoveCalculator {

    public static boolean enabled = true;
    public static double pollenFlightTimeScale = 1.0;
    public static double nectarFlightTimeScale = 1.0;

    private static final int MAX_ITERATIONS = 12;
    private static final double POSITION_TOLERANCE_INCHES = 0.05;

    public static Pose effectivePose(Pose turretPose, Pose robotPose, Velocity fieldVelocity,
                                     Pose goal, boolean nectar) {
        if (!enabled || !ShooterConstants.useCalculator) return turretPose;

        // Pedro gives center velocity in field inches/s and CCW omega in rad/s.
        // The velocity of the offset pivot is center velocity + omega cross offset.
        double vx = fieldVelocity.vx - fieldVelocity.omega * (turretPose.y() - robotPose.y());
        double vy = fieldVelocity.vy + fieldVelocity.omega * (turretPose.x() - robotPose.x());
        double speed = Math.hypot(vx, vy);
        if (!Double.isFinite(speed) || speed == 0) return turretPose;

        double flightTimeScale = nectar ? nectarFlightTimeScale : pollenFlightTimeScale;
        Pose effective = turretPose;
        double previousTime = 0;
        for (int i = 0; i < MAX_ITERATIONS; i++) {
            double time = ShooterCalculator.flightTime(effective, goal, nectar) * flightTimeScale;
            if (!Double.isFinite(time) || time <= 0) return turretPose;

            // Inherited velocity carries the ball by v*t, so aim as if launched from p + v*t.
            // This is a virtual translation. The turret still references current chassis heading.
            Pose next = new Pose(turretPose.x() + vx * time, turretPose.y() + vy * time, turretPose.heading());
            if (speed * Math.abs(time - previousTime) <= POSITION_TOLERANCE_INCHES) return next;
            effective = next;
            previousTime = time;
        }
        return turretPose;
    }
}
