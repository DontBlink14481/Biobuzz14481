package org.firstinspires.ftc.teamcode.opmodes.testers.claude;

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
    private static final double[] TARGETS = {-90, 0, 90, 180};
    // every gain is tested both directions on both sides, and across 180 both ways (150 -> -150 -> 150)
    private static final double[] STEPS = {90, 0, -90, 0, 150, -150, 150, 0};
    private static final double STEP_MS = 1500, SETTLE_DEG = 1.5, MAX_OVERSHOOT_DEG = 2.5, KF_MARGIN = 1.1;
    private static final double[] KP = {0.5, 0.75, 1, 1.5, 2, 2.5, 3, 4, 5, 6};
    private static final double[] KD = {0.02, 0.05, 0.1, 0.15, 0.2, 0.3};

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
        MyTelem.addLine("press start: the turret homes, finds kF at -90, 0, 90 and 180, then steps between them (and across 180) for a few minutes");
        MyTelem.update();
        waitForStart();

        phase = "homing";
        RobotStates.turretState = Turret.TurretState.HOMING;
        while (opModeIsActive()) {
            tick();
            robot.turret.periodic();
            if (robot.turret.isHomed()) break;
        }

        // strong temporary gains just to get to each spot
        NewTurretStuffConstants.kI = 0;
        NewTurretStuffConstants.kD = 0;
        NewTurretStuffConstants.kP = 1;
        NewTurretStuffConstants.kF = 0.8;
        double maxBreakaway = 0;
        for (double target : TARGETS) {
            phase = String.format("moving to %.0f", target);
            step(target);
            maxBreakaway = Math.max(maxBreakaway, breakaway(1, target));
            phase = String.format("moving to %.0f", target);
            step(target);
            maxBreakaway = Math.max(maxBreakaway, breakaway(-1, target));
            if (!opModeIsActive()) return;
        }
        // kF = highest power that it took to start moving anywhere, plus 10%
        double kF = Math.min(1, KF_MARGIN * maxBreakaway);
        NewTurretStuffConstants.kF = kF;
        results = String.format("kF %.3f", kF);

        NewTurretStuffConstants.kP = KP[0];
        phase = "moving to 0";
        step(0);
        double bestKP = KP[0], bestSettle = STEP_MS, nextKP = 0;
        for (double kP : KP) {
            NewTurretStuffConstants.kP = kP;
            phase = String.format("kP %.2f", kP);
            double[] r = steps();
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
                NewTurretStuffConstants.kD = kD;
                phase = String.format("kP %.2f, kD %.2f", nextKP, kD);
                double[] r = steps();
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
        results += String.format(", kP %.2f, kD %.2f", bestKP, bestKD);

        phase = "done: holding forward";
        TurretConstants.targetAngleTesting = 0;
        RobotStates.turretState = Turret.TurretState.TUNING;
        while (opModeIsActive()) {
            tick();
            robot.turret.periodic();
            MyTelem.addLine("put these in NewTurretStuffConstants:");
            MyTelem.addData("kF", NewTurretStuffConstants.kF);
            MyTelem.addData("kP", NewTurretStuffConstants.kP);
            MyTelem.addData("kI", 0);
            MyTelem.addData("kD", NewTurretStuffConstants.kD);
            MyTelem.addData("worst settle ms", bestSettle >= STEP_MS ? "didn't settle" : bestSettle);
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

    // lowest power that moves the turret 2 deg from where it sits
    private double breakaway(int dir, double at) {
        phase = String.format("finding kF at %.0f, turning %s", at, dir > 0 ? "left" : "right");
        RobotStates.turretState = Turret.TurretState.OFF;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < 500) {
            tick();
            robot.turret.setPower(0);
        }
        double start = robot.turret.getAngle(AngleUnit.DEGREES), power = 0;
        timer.reset();
        while (opModeIsActive() && power < 1) {
            tick();
            power = 0.1 * timer.seconds();
            robot.turret.setPower(dir * power);
            if (Math.abs(AngleUnit.normalizeDegrees(robot.turret.getAngle(AngleUnit.DEGREES) - start)) > 2) break;
        }
        robot.turret.setPower(0);
        return power;
    }

    // {worst overshoot deg, worst settle ms} over all STEPS
    private double[] steps() {
        double overshoot = 0, settle = 0;
        for (double to : STEPS) {
            double[] r = step(to);
            overshoot = Math.max(overshoot, r[0]);
            settle = Math.max(settle, r[1]);
        }
        return new double[]{overshoot, settle};
    }

    private double[] step(double to) {
        double from = robot.turret.getAngle(AngleUnit.DEGREES);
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
