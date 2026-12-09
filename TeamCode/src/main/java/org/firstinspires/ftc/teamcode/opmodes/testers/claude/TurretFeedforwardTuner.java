package org.firstinspires.ftc.teamcode.opmodes.testers.claude;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.utils.constants.TurretConstants;

import java.util.ArrayList;
import java.util.List;

@Config
@TeleOp(name = "Motor Turret 3 Feedforward")
public class TurretFeedforwardTuner extends LinearOpMode {
    public static double rampPerSec = 0.3, startPower = 0.05, maxPower = 0.6, maxTravelDeg = 150, loopMs = 20;
    private static final int SPAN = 3;

    private static class Result {
        double breakaway = Double.NaN, stopPower = Double.NaN, kS = Double.NaN, kV = Double.NaN, kA = Double.NaN;
        double travelDeg = 0;
        int samples = 0;
        String problem = "";
    }

    @Override
    public void runOpMode() {
        MyTelem.init(telemetry);
        Robot robot = new Robot(hardwareMap, false);
        robot.turret.turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        MyTelem.addLine("press start: the shooter spins up to " + Math.round(TurretConstants.testShooterRPM)
                + " RPM (testShooterRPM, 0 = off), then the turret speeds up and slows down once each way. It can turn up to about "
                + Math.round(maxTravelDeg + 70) + " deg each way, so make sure the wires have room.");
        MyTelem.update();
        waitForStart();
        MyTelem.intervalMs = 100;

        startShooter(robot);
        Result plus = rampTest(robot, 1);
        pause(robot, 500);
        Result minus = plus.problem.isEmpty() ? rampTest(robot, -1) : new Result();
        ShooterConstants.targetRPM = 0;
        robot.shooter.periodic();

        double kS = average(plus.kS, minus.kS), kV = average(plus.kV, minus.kV), kA = Math.max(0, average(plus.kA, minus.kA));
        double kStatic = larger(plus.breakaway, minus.breakaway) + 0.05;
        while (opModeIsActive()) {
            if (!plus.problem.isEmpty() || !minus.problem.isEmpty()) {
                MyTelem.addLine("didn't finish: " + plus.problem + " " + minus.problem);
            } else {
                MyTelem.addLine("put these in NewTurretStuffConstants:");
                MyTelem.addData("kS", kS);
                MyTelem.addData("kV", kV);
                MyTelem.addData("kA", kA);
                MyTelem.addData("kStatic", kStatic);
                MyTelem.addData("maxVel at most (rad/s)", 0.8 * (1 - kS) / kV);
                if (kStatic > 0.3) {
                    MyTelem.addLine("needing over 0.25 power to get moving is a lot for a turret. Check the gear mesh, "
                            + "the bearing and the wires for a spot that drags.");
                }
                if (Math.abs(plus.kS - minus.kS) > 0.25 * kS) {
                    MyTelem.addLine("one way takes noticeably more power than the other, so something is rubbing on one side");
                }
            }
            MyTelem.addLine();
            MyTelem.addLine("each way, + / -");
            MyTelem.addData("power that got it moving", format(plus.breakaway) + " / " + format(minus.breakaway));
            MyTelem.addData("power where it stopped", format(plus.stopPower) + " / " + format(minus.stopPower));
            MyTelem.addData("kS", format(plus.kS) + " / " + format(minus.kS));
            MyTelem.addData("kV", format(plus.kV) + " / " + format(minus.kV));
            MyTelem.addData("kA", format(plus.kA) + " / " + format(minus.kA));
            MyTelem.addData("samples", plus.samples + " / " + minus.samples);
            MyTelem.addData("turned deg", Math.round(plus.travelDeg) + " / " + Math.round(minus.travelDeg));
            MyTelem.update();
        }
    }

    private void startShooter(Robot robot) {
        if (TurretConstants.testShooterRPM <= 0) return;
        RobotStates.shooterState = Shooter.ShooterState.MANUAL;
        ShooterConstants.targetRPM = TurretConstants.testShooterRPM;
        ElapsedTime spin = new ElapsedTime();
        while (opModeIsActive() && spin.seconds() < 4 && !(robot.shooter.atRPM() && spin.seconds() > 1.5)) {
            robot.clearBulkCache();
            robot.shooter.periodic();
            MyTelem.addLine("spinning up the shooter so the turret shakes like it does in a match");
            MyTelem.addData("shooter RPM", robot.shooter.getRPM());
            MyTelem.update();
        }
    }

    private void pause(Robot robot, double ms) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < ms) {
            robot.clearBulkCache();
            if (TurretConstants.testShooterRPM > 0) robot.shooter.periodic();
        }
    }

    private Result rampTest(Robot robot, int dir) {
        Result result = new Result();
        List<double[]> history = new ArrayList<>();
        double degPerTick = NewTurretStuffConstants.encoderSign * NewTurretStuffConstants.ticksToDeg;
        ElapsedTime clock = new ElapsedTime();
        robot.clearBulkCache();
        int startTicks = robot.turret.getTicks();
        double last = clock.seconds(), power = startPower, breakTime = -1;
        boolean up = true;
        robot.turret.setPower(dir * power);
        double applied = power;
        history.add(new double[]{last, 0, applied});

        while (opModeIsActive()) {
            while (opModeIsActive() && (clock.seconds() - last) * 1000 < loopMs) idle();
            robot.clearBulkCache();
            if (TurretConstants.testShooterRPM > 0) robot.shooter.periodic();
            double now = clock.seconds(), dt = Math.max(now - last, 1e-3);
            double travel = Math.toRadians(dir * (robot.turret.getTicks() - startTicks) * degPerTick);
            double speed = (travel - history.get(history.size() - 1)[1]) / dt;
            history.add(new double[]{now, travel, applied});
            last = now;
            result.travelDeg = Math.toDegrees(travel);

            if (result.travelDeg < -5) {
                result.problem = "it turned the wrong way for the power, so encoderSign is flipped.";
                break;
            }
            if (up) {
                if (breakTime < 0 && speed > Math.toRadians(3) && result.travelDeg > 0.5) {
                    result.breakaway = applied;
                    breakTime = now;
                }
                if (power >= maxPower || result.travelDeg > maxTravelDeg) up = false;
                else power = Math.min(maxPower, power + rampPerSec * dt);
            } else {
                if (speedOver(history, 0.1) < Math.toRadians(1)) {
                    result.stopPower = applied;
                    break;
                }
                power -= rampPerSec * dt;
                if (power <= 0) break;
            }
            robot.turret.setPower(dir * power);
            applied = power;

            MyTelem.addLine(dir > 0 ? "turning +" : "turning -");
            MyTelem.addData("power", power);
            MyTelem.addData("speed deg/s", Math.toDegrees(speed));
            MyTelem.addData("turned deg", result.travelDeg);
            MyTelem.update();
        }
        robot.turret.setPower(0);

        if (result.problem.isEmpty() && breakTime < 0) {
            result.problem = "it never started turning: raise maxPower or check the motor and encoder.";
        }
        if (result.problem.isEmpty()) fit(history, breakTime, result);
        return result;
    }

    private static double speedOver(List<double[]> history, double seconds) {
        double[] newest = history.get(history.size() - 1);
        int j = history.size() - 1;
        while (j > 0 && newest[0] - history.get(j - 1)[0] <= seconds) j--;
        j = Math.max(j - 1, 0);
        double[] old = history.get(j);
        return (newest[1] - old[1]) / Math.max(newest[0] - old[0], 1e-3);
    }

    private static void fit(List<double[]> history, double breakTime, Result result) {
        int n = history.size();
        double[] speed = new double[n];
        for (int i = SPAN; i < n - SPAN; i++) {
            speed[i] = (history.get(i + SPAN)[1] - history.get(i - SPAN)[1])
                    / Math.max(history.get(i + SPAN)[0] - history.get(i - SPAN)[0], 1e-3);
        }
        double[][] a = new double[3][3];
        double[] b = new double[3];
        int samples = 0;
        for (int i = 2 * SPAN; i < n - 2 * SPAN; i++) {
            if (history.get(i)[0] < breakTime + 0.25 || speed[i] < 0.15) continue;
            double accel = (speed[i + SPAN] - speed[i - SPAN])
                    / Math.max(history.get(i + SPAN)[0] - history.get(i - SPAN)[0], 1e-3);
            double power = 0;
            for (int j = i - SPAN + 1; j <= i + SPAN; j++) power += history.get(j)[2];
            power /= 2 * SPAN;
            double[] x = {1, speed[i], accel};
            for (int r = 0; r < 3; r++) {
                for (int c = 0; c < 3; c++) a[r][c] += x[r] * x[c];
                b[r] += x[r] * power;
            }
            samples++;
        }
        result.samples = samples;
        if (samples < 10) {
            result.problem = "only " + samples + " usable loops: raise maxPower or maxTravelDeg.";
            return;
        }
        double[] k = solve(a, b);
        result.kS = k[0];
        result.kV = k[1];
        result.kA = k[2];
    }

    private static double[] solve(double[][] a, double[] b) {
        double det = det(a);
        double[] out = new double[3];
        for (int col = 0; col < 3; col++) {
            double[][] m = new double[3][3];
            for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) m[r][c] = c == col ? b[r] : a[r][c];
            out[col] = det(m) / det;
        }
        return out;
    }

    private static double det(double[][] m) {
        return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    }

    private static double average(double a, double b) {
        if (Double.isNaN(a)) return b;
        if (Double.isNaN(b)) return a;
        return (a + b) / 2;
    }

    private static double larger(double a, double b) {
        if (Double.isNaN(a)) return b;
        if (Double.isNaN(b)) return a;
        return Math.max(a, b);
    }

    private static String format(double x) {
        return Double.isNaN(x) ? "-" : String.format("%.3f", x);
    }
}
