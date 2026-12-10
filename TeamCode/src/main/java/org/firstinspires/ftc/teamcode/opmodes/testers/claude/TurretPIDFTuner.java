package org.firstinspires.ftc.teamcode.opmodes.testers.claude;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.utils.constants.TurretConstants;

@Config
@TeleOp(name = "Turret PIDF Tuner")
public class TurretPIDFTuner extends LinearOpMode {
    public static boolean autoStep = true;
    public static double stepA = 0, stepB = 30, stepMs = 2500, settleDeg = 1;
    public static double shooterRPM = 2900;

    public void runOpMode() {
        MyTelem.init(telemetry);
        Robot robot = new Robot(hardwareMap);
        MyTelem.addLine("press start: the turret homes, then steps between stepA and stepB with the shooter at shooterRPM (0 = off)");
        MyTelem.addLine("autoStep false: type targetAngleTesting yourself. tuneSweepDeg 30 makes the target swing like driving");
        MyTelem.update();
        waitForStart();

        TurretConstants.targetAngleTesting = stepA;
        RobotStates.turretState = Turret.TurretState.HOMING;
        RobotStates.shooterState = Shooter.ShooterState.MANUAL;
        ElapsedTime stepTimer = new ElapsedTime();
        boolean onB = false;
        double lastTarget = stepA, from = stepA, overshoot = 0, settleMs = 0, lastOvershoot = 0, lastSettleMs = 0;

        while (opModeIsActive()) {
            ShooterConstants.targetRPM = shooterRPM;
            robot.update();
            if (RobotStates.turretState == Turret.TurretState.HOMING) {
                MyTelem.addLine("homing, wait");
                if (robot.turret.isHomed()) {
                    RobotStates.turretState = Turret.TurretState.TUNING;
                    stepTimer.reset();
                }
                continue;
            }

            if (autoStep && stepTimer.milliseconds() > stepMs) {
                onB = !onB;
                TurretConstants.targetAngleTesting = onB ? stepB : stepA;
            }
            double target = TurretConstants.targetAngleTesting;
            if (target != lastTarget) {
                robot.turret.resetPid();
                from = lastTarget;
                lastTarget = target;
                lastOvershoot = overshoot;
                lastSettleMs = settleMs;
                overshoot = 0;
                settleMs = 0;
                stepTimer.reset();
            }

            double angle = robot.turret.getAngle(AngleUnit.DEGREES);
            double error = AngleUnit.normalizeDegrees(target - angle);
            double dir = Math.signum(AngleUnit.normalizeDegrees(target - from));
            overshoot = Math.max(overshoot, -dir * error);
            if (Math.abs(error) > settleDeg) settleMs = stepTimer.milliseconds();

            MyTelem.addData("p i d f", TurretConstants.p + " " + TurretConstants.i + " " + TurretConstants.d + " " + TurretConstants.f);
            MyTelem.addData("target deg", target);
            MyTelem.addData("angle deg", angle);
            MyTelem.addData("error deg", error);
            MyTelem.addData("last step overshoot deg", lastOvershoot);
            MyTelem.addData("last step settle ms", lastSettleMs >= stepMs - 50 ? "didn't settle" : lastSettleMs);
            MyTelem.addLine("overshoots or rocks: raise d or lower f. stops short of the target: raise f. slow: raise p");
        }
    }
}
