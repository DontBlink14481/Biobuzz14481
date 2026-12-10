package org.firstinspires.ftc.teamcode.robot.calculations;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.Range;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.utils.constants.ShooterConstants;

@Config
public class ShooterCalculator {

    private static final double GRAVITY = 386.09;
    private static final double DT = 0.002;

    public static double speedPerRPM = 0.07539;
    public static double lift = -0.000307;
    public static double drag = 0.001077;
    public static double launchHeight = 10.9;

    public static double angle60 = 70.49, angle66 = 72.82, angle71 = 73.55;
    private static final double[] POLLEN_DISTANCE = {30, 40, 50, 60, 70};
    private static final double[] POLLEN_HOOD = {0.66, 0.63, 0.60, 0.60, 0.60};


    private static final double[] NECTAR_DISTANCE = {30, 40, 50, 60};
    private static final double[] NECTAR_HOOD = {0.75, 0.71, 0.71, 0.60};
    private static final double[] NECTAR_RPM = {3050, 3250, 3255, 3225};

    private static final double TABLE_MIN = 24, TABLE_MAX = 130, TABLE_STEP = 2;
    private static double[] rpmTable, tableKey;

    public static double distance(Pose turretPose, Pose goalPose) {
        return Math.hypot(goalPose.x() - turretPose.x(), goalPose.y() - turretPose.y());
    }

    public static CalculationResult calculate(Pose turretPose, Pose goalPose) {
        return calculate(turretPose, goalPose, false);
    }

    public static CalculationResult calculate(Pose turretPose, Pose goalPose, boolean nectar) {
        double dx = goalPose.x() - turretPose.x();
        double dy = goalPose.y() - turretPose.y();
        double turretAngleRad = Math.atan2(dy, dx);
        double d = Math.hypot(dx, dy) + ShooterConstants.distanceOffset;

        if (nectar) {
            double hood = lookup(NECTAR_DISTANCE, NECTAR_HOOD, d);
            double rpm = lookup(NECTAR_DISTANCE, NECTAR_RPM, d) + ShooterConstants.nectarRpmOffset;
            return new CalculationResult(hoodToAngle(hood), turretAngleRad, rpm, true);
        }

        d += ShooterConstants.pollenAimDepth;

        if (rpmTable == null || !Arrays.equals(tableKey, tableKey())) buildTable();

        double index = (Range.clip(d, TABLE_MIN, TABLE_MAX) - TABLE_MIN) / TABLE_STEP;
        int i = Math.min((int) index, rpmTable.length - 2);
        double rpm = rpmTable[i] + (index - i) * (rpmTable[i + 1] - rpmTable[i]);
        if (Double.isNaN(rpm)) return CalculationResult.invalid(turretAngleRad);

        double hood = lookup(POLLEN_DISTANCE, POLLEN_HOOD, d);

        if(d >= 100){
            return new CalculationResult(0.6, turretAngleRad, 3000, true);
        }
        return new CalculationResult(hoodToAngle(hood), turretAngleRad, rpm + ShooterConstants.nectarRpmOffset, true);
    }

    public static void buildTable() {
        int n = (int) Math.round((TABLE_MAX - TABLE_MIN) / TABLE_STEP) + 1;
        rpmTable = new double[n];
        for (int i = 0; i < n; i++) rpmTable[i] = solveRPM(TABLE_MIN + i * TABLE_STEP);
        tableKey = tableKey();
    }

    private static double[] tableKey() {
        return new double[]{speedPerRPM, lift, drag, launchHeight, angle60, angle66, angle71,
                ShooterConstants.goalHeightInches, ShooterConstants.maxRPM};
    }

    private static double solveRPM(double d) {
        double h = ShooterConstants.goalHeightInches - launchHeight;
        double theta = Math.toRadians(launchAngle(lookup(POLLEN_DISTANCE, POLLEN_HOOD, d)));

        // (monotomic function so we can binary search) the ball's height at the goal goes up with launch speed, so bisect on rpm
        double low = 0, high = ShooterConstants.maxRPM;
        if (heightAt(high * speedPerRPM, theta, d) < h) return Double.NaN;
        for (int i = 0; i < 12; i++) {
            double mid = (low + high) / 2;
            if (heightAt(mid * speedPerRPM, theta, d) < h) low = mid;
            else high = mid;
        }
        return high;
    }

    private static double hoodToAngle(double hood) {
        double min = Math.toRadians(ShooterConstants.hoodMinDeg);
        double max = Math.toRadians(ShooterConstants.hoodMaxDeg);
        return Range.scale(hood, ShooterConstants.hoodMin, ShooterConstants.hoodMax, min, max);
    }

    public static double angleToHood(double angleRad) {
        double min = Math.toRadians(ShooterConstants.hoodMinDeg);
        double max = Math.toRadians(ShooterConstants.hoodMaxDeg);
        return Range.scale(angleRad, min, max, ShooterConstants.hoodMin, ShooterConstants.hoodMax);
    }

    private static double launchAngle(double hood) {
        if (hood <= 0.66) return Range.scale(hood, 0.60, 0.66, angle60, angle66);
        return Range.scale(hood, 0.66, 0.71, angle66, angle71);
    }

    // lienar regression for distance
    private static double lookup(double[] distances, double[] values, double d) {
        if (d <= distances[0]) return values[0];
        for (int i = 1; i < distances.length; i++) {
            if (d <= distances[i]) return Range.scale(d, distances[i - 1], distances[i], values[i - 1], values[i]);
        }
        return values[values.length - 1];
    }

    static double flightTime(Pose turretPose, Pose goalPose, boolean nectar) {
        CalculationResult shot = calculate(turretPose, goalPose, nectar);
        double rpm = Math.min(shot.rpm, ShooterConstants.maxRPM);
        double d = distance(turretPose, goalPose) + ShooterConstants.distanceOffset;
        if (!nectar) d += ShooterConstants.pollenAimDepth;
        if (!shot.valid || !Double.isFinite(rpm) || rpm <= 0 || d <= 0) return Double.NaN;
        
        double hood = Math.max(POLLEN_HOOD[POLLEN_HOOD.length - 1], angleToHood(shot.hoodAngleRad));
        double theta = Math.toRadians(launchAngle(hood));
        return simulate(rpm * speedPerRPM, theta, d, true);
    }

    // a_x = -lift*v0*v_y - drag*|v|*v_x
    // a_y = -g + lift*v0*v_x - drag*|v|*v_y
    private static double heightAt(double v0, double theta, double d) {
        return simulate(v0, theta, d, false);
    }

    private static double simulate(double v0, double theta, double d, boolean returnTime) {
        double x = 0, y = 0, time = 0;
        double vx = v0 * Math.cos(theta), vy = v0 * Math.sin(theta);
        while (x < d && time < 3.0) {
            double speed = Math.sqrt(vx * vx + vy * vy);
            double ax = -lift * v0 * vy - drag * speed * vx;
            double ay = -GRAVITY + lift * v0 * vx - drag * speed * vy;
            if (returnTime && x + vx * DT >= d) return time + (d - x) / vx;
            x += vx * DT;
            time += DT;
            y += vy * DT;
            vx += ax * DT;
            vy += ay * DT;
            if (vx <= 0 || y < -launchHeight) return Double.NEGATIVE_INFINITY;
        }
        return returnTime || x < d ? Double.NEGATIVE_INFINITY : y;
    }
}
