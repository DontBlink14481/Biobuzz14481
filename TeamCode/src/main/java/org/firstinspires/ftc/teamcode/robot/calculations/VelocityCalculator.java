package org.firstinspires.ftc.teamcode.robot.calculations;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.util.MathUtils;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.utils.constants.TurretConstants;

/**
 * Shoot on the move (SOTM paper). The ball keeps the robot's velocity, so aim and pick RPM/hood as if
 * it left from where that velocity carries it during the flight: turret pivot + v * flightTime.
 */
@Config
public class VelocityCalculator {
    public static boolean enabled = true;
    public static double latencySec = 0.04;                       // aim from where the robot is when the ball leaves
    public static double pollenTimeScale = 1, nectarTimeScale = 1; // filmed flight time / predicted
    public static double farShotTime = 1.0;                        // flight time of the fixed long shot (100+ in)
    public static double kV = 0, kS = 0;                           // turret feedforward, from "Motor Turret 3 Feedforward"
    public static boolean gate = true;                             // while shooting, only feed when aimed and up to speed
    public static double aimToleranceDeg = 3, gateTimeoutMs = 750;

    public static double turretRate, flightTime;
    public static boolean fireReady = true;

    private static final double LOOKAHEAD = 0.03;
    private static final ElapsedTime gateTimer = new ElapsedTime();

    /** Call once a loop. Returns the pose to aim and range from, with the chassis heading at release. */
    public static Pose update(Robot robot, Velocity v) {
        if (!Double.isFinite(v.vx + v.vy + v.omega)) v = Velocity.zero();
        Pose goal = Robot.getGoalPose(), aim = Robot.getAimPose();
        boolean nectar = robot.intake.inNectarMode();
        Twist twist = v.toTwist(Robot.pose.heading());
        Pose release = Robot.pose.exp(twist, enabled ? latencySec : 0);
        // turret feedforward = how fast the aim heading turns (solve again a moment later) minus the chassis spin
        double later = headingTo(aim, launchPoint(release.exp(twist, LOOKAHEAD), v, goal, nectar));
        Pose effective = launchPoint(release, v, goal, nectar);
        double aimHeading = headingTo(aim, effective);
        turretRate = MathUtils.normalizeRadians(later - aimHeading, false) / LOOKAHEAD - v.omega;
        updateGate(robot, aimHeading);
        return new Pose(effective.x(), effective.y(), release.heading());
    }

    /** The transfer may push balls unless we're shooting and the shot isn't lined up. */
    public static boolean feedAllowed() {
        return RobotStates.blockerState != Blocker.BlockerState.UNBLOCKED || fireReady;
    }

    /** Power to add to the turret PID while it tracks (paper eq. 24). kS only when kF isn't already pushing. */
    public static double turretFeedforward(double kF) {
        if (!tracking()) return 0;
        return kV * turretRate + (kF == 0 && Math.abs(turretRate) > 0.05 ? kS * Math.signum(turretRate) : 0);
    }

    // turret pivot (distFromCenter behind center) moved by its own velocity times the flight time
    private static Pose launchPoint(Pose robot, Velocity v, Pose goal, boolean nectar) {
        double h = robot.heading(), r = TurretConstants.distFromCenter;
        double px = robot.x() - r * Math.cos(h), py = robot.y() - r * Math.sin(h);
        double vx = v.vx + v.omega * r * Math.sin(h), vy = v.vy - v.omega * r * Math.cos(h);
        flightTime = enabled && ShooterConstants.useCalculator ? solve(px, py, vx, vy, goal, nectar) : 0;
        return new Pose(px + vx * flightTime, py + vy * flightTime, h);
    }

    // Flight time t where time(p + v t) = t. g(t) = time(p + v t) - t is positive at 0 and negative at 3 s,
    // so false position with the Illinois fix always lands on it (about 6 time() calls).
    private static double solve(double px, double py, double vx, double vy, Pose goal, boolean nectar) {
        double speed = Math.hypot(vx, vy);
        double a = 0, fa = time(px, py, goal, nectar);
        if (speed < 0.5) return fa;
        double b = 3, fb = time(px + vx * b, py + vy * b, goal, nectar) - b;
        if (fb >= 0) return fa;
        double c = fa;
        for (int i = 0, side = 0; i < 20; i++) {
            c = (a * fb - b * fa) / (fb - fa);
            double fc = time(px + vx * c, py + vy * c, goal, nectar) - c;
            if (Math.abs(fc) * speed < 0.01) break;
            if (fc < 0) { b = c; fb = fc; if (side < 0) fa /= 2; side = -1; }
            else { a = c; fa = fc; if (side > 0) fb /= 2; side = 1; }
        }
        return c;
    }

    private static double time(double x, double y, Pose goal, boolean nectar) {
        double t = ShooterCalculator.flightTime(new Pose(x, y, 0), goal, nectar);
        return Double.isFinite(t) && t > 0 ? t * (nectar ? nectarTimeScale : pollenTimeScale) : farShotTime;
    }

    // Paper sec. 12: while the blocker is open, feed only when the turret points where this shot has to go and
    // the flywheel is back up to speed. Opens anyway after gateTimeoutMs so an auto can't stall.
    private static void updateGate(Robot robot, double aimHeading) {
        double trim = Math.toRadians(Turret.turretOffset * TurretConstants.degreesPerTurretTooth);
        double error = tracking() && robot.turret.isHomed() ? MathUtils.normalizeRadians(
                aimHeading + trim - Robot.pose.heading() - robot.turret.getAngle(), false) : 0;
        boolean ready = Math.abs(error) < Math.toRadians(aimToleranceDeg)
                && robot.shooter.getRPM() > robot.shooter.getTargetRPM() - ShooterConstants.rpmTolerance;
        if (ready || RobotStates.blockerState != Blocker.BlockerState.UNBLOCKED
                || RobotStates.intakeState != Intake.IntakeState.IN) gateTimer.reset();
        fireReady = !gate || ready || gateTimer.milliseconds() > gateTimeoutMs;

        MyTelem.addData("sotm flight s", flightTime);
        MyTelem.addData("sotm aim error deg", Math.toDegrees(error));
        MyTelem.addData("sotm fire ready", fireReady);
    }

    private static boolean tracking() {
        return RobotStates.turretState == Turret.TurretState.CONTINUOUS || RobotStates.turretState == Turret.TurretState.SET;
    }

    private static double headingTo(Pose target, Pose from) {
        return Math.atan2(target.y() - from.y(), target.x() - from.x());
    }
}
