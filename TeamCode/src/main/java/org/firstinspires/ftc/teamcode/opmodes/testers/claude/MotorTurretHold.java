package org.firstinspires.ftc.teamcode.opmodes.testers.claude;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.utils.constants.TurretConstants;

@TeleOp(name = "Motor Turret 2 Hold")
public class MotorTurretHold extends LinearOpMode {
    public void runOpMode() {
        MyTelem.init(telemetry);
        if (!RobotStates.CRTurret) {
            MyTelem.addLine("CRTurret is false: set it true in RobotStates, then restart this OpMode");
            MyTelem.update();
            waitForStart();
            return;
        }
        Robot robot = new Robot(hardwareMap);
        MyTelem.addLine("press start: the turret homes, then aims at TurretConstants.targetAngleTesting, with the shooter "
                + "spinning at testShooterRPM (0 = off) so it shakes like a match");
        MyTelem.update();
        waitForStart();

        RobotStates.turretState = Turret.TurretState.HOMING;
        RobotStates.shooterState = Shooter.ShooterState.MANUAL;
        while (opModeIsActive()) {
            robot.clearBulkCache();
            robot.updatePose();
            ShooterConstants.targetRPM = TurretConstants.testShooterRPM;
            robot.shooter.periodic();
            robot.turret.periodic();
            if (RobotStates.turretState == Turret.TurretState.HOMING && robot.turret.isHomed()) {
                RobotStates.turretState = Turret.TurretState.TUNING;
            }

            MyTelem.addData("state", RobotStates.turretState);
            MyTelem.addData("target deg", TurretConstants.targetAngleTesting);
            MyTelem.addData("angle deg", robot.turret.getAngle(AngleUnit.DEGREES));
            MyTelem.addData("ticks", robot.turret.getTicks());
            MyTelem.addLine("Dashboard: change targetAngleTesting to step it. Set tuneSweepDeg (try 30) to make the target "
                    + "swing like it does while driving. Graph turret error deg, turret planned speed deg/s and turret speed deg/s");
            MyTelem.update();
        }
    }
}
