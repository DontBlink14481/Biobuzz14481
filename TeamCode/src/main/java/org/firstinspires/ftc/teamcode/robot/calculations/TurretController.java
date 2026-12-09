package org.firstinspires.ftc.teamcode.robot.calculations;

import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.breakawayRamp;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.frictionBlend;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.holdTolDeg;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.kA;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.kS;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.kStatic;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.kV;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.maxAccel;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.maxVel;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.posGain;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.rateDeadband;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.rateFilterMs;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.refineMs;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.releaseTolDeg;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.settleSpeed;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.speedWindowMs;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.stuckSpeed;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.velP;

import java.util.ArrayDeque;

public class TurretController {
    private static final double DECEL_MULT = 2;

    private boolean active, holding;
    private double plannedSpeed, rateFiltered, stuckSec, outsideSec;
    private final ArrayDeque<double[]> window = new ArrayDeque<>();

    public double lastError, lastSpeed, lastTargetRate, lastPlannedSpeed, lastPower;

    public void reset() {
        active = false;
        holding = false;
    }

    public boolean isHolding() {
        return holding;
    }

    public double update(double error, double speed, double targetRate, double dt) {
        dt = clip(dt, 1e-3, 0.1);
        if (!active) {
            active = true;
            plannedSpeed = speed;
            rateFiltered = targetRate;
            holding = false;
            stuckSec = 0;
            outsideSec = 0;
            window.clear();
        }

        window.addLast(new double[]{speed * dt, dt});
        while (window.size() > 1 && dtAfterOldest() >= speedWindowMs / 1000) window.removeFirst();
        double moved = 0, time = 0;
        for (double[] entry : window) moved += entry[0];
        for (double[] entry : window) time += entry[1];
        double averageSpeed = moved / time;

        double alpha = rateFilterMs > 0 ? dt / (rateFilterMs / 1000 + dt) : 1;
        rateFiltered += alpha * (targetRate - rateFiltered);
        double rate = Math.abs(rateFiltered) > rateDeadband ? rateFiltered : 0;

        double absError = Math.abs(error);
        if (holding) {
            outsideSec = absError > Math.toRadians(holdTolDeg) ? outsideSec + dt : 0;
            if (absError > Math.toRadians(releaseTolDeg) || rate != 0 || outsideSec * 1000 > refineMs) {
                holding = false;
                outsideSec = 0;
                plannedSpeed = speed;
            }
        } else if (absError < Math.toRadians(holdTolDeg) && rate == 0 && Math.min(Math.abs(speed), Math.abs(averageSpeed)) < settleSpeed) {
            holding = true;
        }
        if (holding) {
            plannedSpeed = 0;
            stuckSec = 0;
            return log(error, speed, rate, 0);
        }

        double wanted = clip(rate + stoppingSpeed(error), -maxVel, maxVel);
        boolean speedingUp = Math.abs(wanted) > Math.abs(plannedSpeed) || Math.signum(wanted) != Math.signum(plannedSpeed);
        double maxChange = maxAccel * dt * (speedingUp ? 1 : DECEL_MULT);
        double change = clip(wanted - plannedSpeed, -maxChange, maxChange);
        plannedSpeed += change;
        double plannedAccel = change / dt;

        double friction = kS * clip(plannedSpeed / frictionBlend, -1, 1);
        if (Math.abs(averageSpeed) < stuckSpeed && Math.abs(plannedSpeed) > stuckSpeed) {
            stuckSec += dt;
            double push = Math.abs(friction);
            friction = Math.signum(plannedSpeed) * Math.min(Math.max(kStatic, push), push + breakawayRamp * stuckSec);
        } else {
            stuckSec = 0;
        }

        double power = friction + kV * plannedSpeed + kA * plannedAccel + velP * (plannedSpeed - speed);
        return log(error, speed, rate, clip(power, -1, 1));
    }

    private double dtAfterOldest() {
        double total = 0;
        boolean first = true;
        for (double[] entry : window) {
            if (first) {
                first = false;
                continue;
            }
            total += entry[1];
        }
        return total;
    }

    private static double stoppingSpeed(double error) {
        double gain = Math.max(posGain, 1e-6), accel = Math.max(maxAccel, 1e-6);
        double linear = accel / (gain * gain);
        if (Math.abs(error) <= linear) return gain * error;
        return Math.signum(error) * Math.sqrt(2 * accel * (Math.abs(error) - linear / 2));
    }

    private double log(double error, double speed, double rate, double power) {
        lastError = error;
        lastSpeed = speed;
        lastTargetRate = rate;
        lastPlannedSpeed = plannedSpeed;
        lastPower = power;
        return power;
    }

    private static double clip(double x, double lo, double hi) {
        return Math.max(lo, Math.min(hi, x));
    }
}
