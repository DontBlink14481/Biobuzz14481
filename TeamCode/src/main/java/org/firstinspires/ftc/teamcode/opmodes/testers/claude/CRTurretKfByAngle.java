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

import java.util.Arrays;

@TeleOp(name = "CR Turret 5 kF By Angle")
public class CRTurretKfByAngle extends LinearOpMode {
    private static final double MOVE_MS = 1500;

    private Robot robot;
    private String phase = "", results = "";

    public void runOpMode() {
        MyTelem.init(telemetry);
        if (!RobotStates.CRTurret) {
            MyTelem.addLine("CRTurret is false: set it true in RobotStates, then restart this OpMode");
            MyTelem.update();
            waitForStart();
            return;
        }
        robot = new Robot(hardwareMap);
        MyTelem.addLine("press start: the turret homes, then finds kF left and right at each angle in kFAngleDeg");
        MyTelem.update();
        waitForStart();

        phase = "homing";
        RobotStates.turretState = Turret.TurretState.HOMING;
        while (opModeIsActive()) {
            tick();
            robot.turret.periodic();
            if (robot.turret.isHomed()) break;
        }

        NewTurretStuffConstants.kFByAngle = false;
        double[] angles = NewTurretStuffConstants.kFAngleDeg;
        double[] left = new double[angles.length], right = new double[angles.length];
        for (int i = 0; i < angles.length; i++) {
            moveTo(angles[i]);
            left[i] = breakaway(1, angles[i]);
            moveTo(angles[i]);
            right[i] = breakaway(-1, angles[i]);
            if (!opModeIsActive()) return;
            results += String.format("%.0f: L %.3f R %.3f  ", angles[i], left[i], right[i]);
        }
        NewTurretStuffConstants.kFLeftByAngle = left;
        NewTurretStuffConstants.kFRightByAngle = right;
        NewTurretStuffConstants.kFByAngle = true;

        phase = "done: holding forward";
        TurretConstants.targetAngleTesting = 0;
        RobotStates.turretState = Turret.TurretState.TUNING;
        while (opModeIsActive()) {
            tick();
            robot.turret.periodic();
            MyTelem.addLine("put these in NewTurretStuffConstants:");
            MyTelem.addData("kFByAngle", true);
            MyTelem.addData("kFAngleDeg", Arrays.toString(angles));
            MyTelem.addData("kFLeftByAngle", Arrays.toString(round(left)));
            MyTelem.addData("kFRightByAngle", Arrays.toString(round(right)));
            MyTelem.addData("angle deg", robot.turret.getAngle(AngleUnit.DEGREES));
        }
    }

    private void tick() {
        MyTelem.addData("phase", phase);
        MyTelem.addData("results", results);
        MyTelem.update();
        robot.clearBulkCache();
        robot.updatePose();
    }

    private void moveTo(double deg) {
        phase = String.format("moving to %.0f", deg);
        TurretConstants.targetAngleTesting = deg;
        RobotStates.turretState = Turret.TurretState.TUNING;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < MOVE_MS) {
            tick();
            robot.turret.periodic();
        }
    }

    private double breakaway(int dir, double deg) {
        phase = String.format("finding kF at %.0f, turning %s", deg, dir > 0 ? "left" : "right");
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

    private static double[] round(double[] v) {
        double[] r = new double[v.length];
        for (int i = 0; i < v.length; i++) r[i] = Math.round(v[i] * 1000) / 1000.0;
        return r;
    }
}
