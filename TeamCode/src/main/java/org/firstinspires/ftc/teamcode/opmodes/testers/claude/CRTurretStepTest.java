package org.firstinspires.ftc.teamcode.opmodes.testers.claude;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.utils.constants.TurretConstants;

@Config
@TeleOp(name = "CR Turret 3 Step")
public class CRTurretStepTest extends LinearOpMode {
    public static double stepA = -90, stepB = 0, stepMs = 2000, settleDeg = 1;

    public void runOpMode() {
        MyTelem.init(telemetry);
        if (!RobotStates.CRTurret) {
            MyTelem.addLine("CRTurret is false: set it true in RobotStates, then restart this OpMode");
            MyTelem.update();
            waitForStart();
            return;
        }
        Robot robot = new Robot(hardwareMap);
        waitForStart();

        TurretConstants.targetAngleTesting = stepA;
        RobotStates.turretState = Turret.TurretState.HOMING;
        ShooterConstants.targetRPM = TurretConstants.testShooterRPM;
        ElapsedTime stepTimer = new ElapsedTime();
        boolean onB = false;
        double from = stepB, overshoot = 0, settleMs = 0, lastOvershoot = 0, lastSettleMs = 0;

        while (opModeIsActive()) {
            robot.update();
            if (RobotStates.turretState == Turret.TurretState.HOMING) {
                MyTelem.addLine("homing, wait");
                if (robot.turret.isHomed()) {
                    RobotStates.turretState = Turret.TurretState.TUNING;
                    from = robot.turret.getAngle(AngleUnit.DEGREES);
                    stepTimer.reset();
                }
                continue;
            }

            if (stepTimer.milliseconds() > stepMs) {
                from = TurretConstants.targetAngleTesting;
                onB = !onB;
                TurretConstants.targetAngleTesting = onB ? stepB : stepA;
                lastOvershoot = overshoot;
                lastSettleMs = settleMs;
                overshoot = 0;
                settleMs = 0;
                stepTimer.reset();
            }

            double target = TurretConstants.targetAngleTesting;
            double angle = robot.turret.getAngle(AngleUnit.DEGREES);
            double error = AngleUnit.normalizeDegrees(target - angle);
            double dir = Math.signum(AngleUnit.normalizeDegrees(target - from));
            overshoot = Math.max(overshoot, -dir * error);
            if (Math.abs(error) > settleDeg) settleMs = stepTimer.milliseconds();

            MyTelem.addData("target deg", target);
            MyTelem.addData("angle deg", angle);
            MyTelem.addData("error deg", error);
            MyTelem.addData("last step overshoot deg", lastOvershoot);
            MyTelem.addData("last step settle ms", lastSettleMs >= stepMs - 50 ? "didn't settle" : lastSettleMs);
            MyTelem.addData("maxAccel", NewTurretStuffConstants.maxAccel);
            MyTelem.addData("velP", NewTurretStuffConstants.velP);
            MyTelem.addData("kS", NewTurretStuffConstants.kS);
            MyTelem.addLine("overshoots: lower maxAccel. buzzes or shakes while moving: lower velP. slow to start: raise breakawayRamp");
        }
    }
}
