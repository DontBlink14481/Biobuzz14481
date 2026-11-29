package org.firstinspires.ftc.teamcode.opmodes.testers;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.TurretConstants;

@TeleOp(name = "CR Turret 4 Auto Tune")
public class CRTurretAutoTune extends LinearOpMode {
    private static final double STEP_A = -90, STEP_B = 0, STEP_MS = 1500, SETTLE_DEG = 1.5, MAX_OVERSHOOT_DEG = 2.5;
    private static final double[] KP = {0.25, 0.3, 0.35, 0.4, 0.45, 0.5, 0.55, 0.6, 0.65, 0.7, 0.75, 0.8, 0.85, 0.9, 0.95, 1.0};
    private static final double[] KD = {0, 0.01, 0.02, 0.03, 0.05, 0.08};

    private Robot robot;
    private String phase = "", results = "", log = "";

    public void runOpMode() {
        MyTelem.init(telemetry);
        if (!RobotStates.CRTurret) {
            MyTelem.addLine("CRTurret is false: set it true in RobotStates, then restart this OpMode");
            MyTelem.update();
            waitForStart();
            return;
        }
        robot = new Robot(hardwareMap);
        MyTelem.addLine("press start: the turret homes, then spins and steps between -90 and 0 for about a minute");
        MyTelem.update();
        waitForStart();

        phase = "homing";
        RobotStates.turretState = Turret.TurretState.HOMING;
        while (opModeIsActive()) {
            tick();
            robot.turret.periodic();
            if (robot.turret.isHomed()) break;
        }

        NewTurretStuffConstants.kI = 0;
        double kFLeft = breakaway(1), kFRight = breakaway(-1);
        if (!opModeIsActive()) return;
        NewTurretStuffConstants.kFLeft = kFLeft;
        NewTurretStuffConstants.kFRight = kFRight;
        results = String.format("kF left %.3f, right %.3f", kFLeft, kFRight);

        NewTurretStuffConstants.kD = 0;
        NewTurretStuffConstants.kP = KP[0];
        phase = "moving to the start angle";
        step(STEP_B, STEP_A);
        step(STEP_B, STEP_A);
        double bestKP = KP[0], bestSettle = STEP_MS, nextKP = 0;
        for (double kP : KP) {
            NewTurretStuffConstants.kP = kP;
            phase = String.format("kP %.2f", kP);
            double[] r = stepPair();
            if (!opModeIsActive()) return;
            log += String.format("kP %.2f: %.1f/%.0f  ", kP, r[0], r[1]);
            if (r[0] > MAX_OVERSHOOT_DEG) {
                nextKP = kP;
                break;
            }
            if (r[1] <= bestSettle) {
                bestKP = kP;
                bestSettle = r[1];
            }
        }

        double bestKD = 0;
        if (nextKP > 0) {
            NewTurretStuffConstants.kP = nextKP;
            for (double kD : KD) {
                if (kD == 0) continue;
                NewTurretStuffConstants.kD = kD;
                phase = String.format("kP %.2f, kD %.2f", nextKP, kD);
                double[] r = stepPair();
                if (!opModeIsActive()) return;
                log += String.format("kP %.2f kD %.2f: %.1f/%.0f  ", nextKP, kD, r[0], r[1]);
                if (r[0] <= MAX_OVERSHOOT_DEG && r[1] < bestSettle) {
                    bestSettle = r[1];
                    bestKP = nextKP;
                    bestKD = kD;
                }
            }
        }
        NewTurretStuffConstants.kP = bestKP;
        NewTurretStuffConstants.kD = bestKD;
        results += String.format(", kP %.2f", bestKP);
        results += String.format(", kD %.2f", bestKD);

        phase = "done: holding forward";
        TurretConstants.targetAngleTesting = 0;
        RobotStates.turretState = Turret.TurretState.TUNING;
        while (opModeIsActive()) {
            tick();
            robot.turret.periodic();
            MyTelem.addLine("put these in NewTurretStuffConstants:");
            MyTelem.addData("kFLeft", NewTurretStuffConstants.kFLeft);
            MyTelem.addData("kFRight", NewTurretStuffConstants.kFRight);
            MyTelem.addData("kP", NewTurretStuffConstants.kP);
            MyTelem.addData("kI", 0);
            MyTelem.addData("kD", NewTurretStuffConstants.kD);
            MyTelem.addData("settle ms", bestSettle >= STEP_MS ? "didn't settle" : bestSettle);
            MyTelem.addData("angle deg", robot.turret.getAngle(AngleUnit.DEGREES));
        }
    }

    private void tick() {
        MyTelem.addData("phase", phase);
        MyTelem.addData("results", results);
        MyTelem.addData("tries (overshoot deg / settle ms)", log);
        MyTelem.update();
        robot.clearBulkCache();
        robot.updatePose();
    }

    private double breakaway(int dir) {
        phase = dir > 0 ? "finding kF, turning left" : "finding kF, turning right";
        RobotStates.turretState = Turret.TurretState.OFF;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < 500) {
            tick();
            robot.turret.setPower(0);
        }
        double start = robot.turret.getAngle(AngleUnit.DEGREES), power = 0;
        timer.reset();
        while (opModeIsActive() && power < 0.5) {
            tick();
            power = 0.1 * timer.seconds();
            robot.turret.setPower(dir * power);
            if (Math.abs(AngleUnit.normalizeDegrees(robot.turret.getAngle(AngleUnit.DEGREES) - start)) > 2) break;
        }
        robot.turret.setPower(0);
        return power;
    }

    // {worst overshoot deg, worst settle ms} over a step each way
    private double[] stepPair() {
        double[] a = step(STEP_A, STEP_B), b = step(STEP_B, STEP_A);
        return new double[]{Math.max(a[0], b[0]), Math.max(a[1], b[1])};
    }

    private double[] step(double from, double to) {
        TurretConstants.targetAngleTesting = to;
        RobotStates.turretState = Turret.TurretState.TUNING;
        double dir = Math.signum(AngleUnit.normalizeDegrees(to - from)), overshoot = 0, settleMs = 0;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < STEP_MS) {
            tick();
            robot.turret.periodic();
            double error = AngleUnit.normalizeDegrees(to - robot.turret.getAngle(AngleUnit.DEGREES));
            overshoot = Math.max(overshoot, -dir * error);
            if (Math.abs(error) > SETTLE_DEG) settleMs = timer.milliseconds();
        }
        return new double[]{overshoot, settleMs >= STEP_MS - 50 ? STEP_MS : settleMs};
    }
}
