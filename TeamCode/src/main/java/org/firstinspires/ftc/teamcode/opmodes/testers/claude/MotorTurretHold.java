package org.firstinspires.ftc.teamcode.opmodes.testers.claude;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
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
        MyTelem.addLine("press start: the turret homes, then holds TurretConstants.targetAngleTesting");
        MyTelem.update();
        waitForStart();

        RobotStates.turretState = Turret.TurretState.HOMING;
        while (opModeIsActive()) {
            robot.clearBulkCache();
            robot.updatePose();
            robot.turret.periodic();
            if (RobotStates.turretState == Turret.TurretState.HOMING && robot.turret.isHomed()) {
                RobotStates.turretState = Turret.TurretState.TUNING;
            }

            double target = TurretConstants.targetAngleTesting;
            double angle = robot.turret.getAngle(AngleUnit.DEGREES);
            MyTelem.addData("state", RobotStates.turretState);
            MyTelem.addData("target deg", target);
            MyTelem.addData("angle deg", angle);
            MyTelem.addData("error deg", AngleUnit.normalizeDegrees(target - angle));
            double errorRad = Math.toRadians(AngleUnit.normalizeDegrees(target - angle));
            // what setAngle should be sending, without the kD part
            double expected = NewTurretStuffConstants.kP * errorRad
                    + (Math.abs(errorRad) > Math.toRadians(1) ? NewTurretStuffConstants.kF * Math.signum(errorRad) : 0);
            MyTelem.addData("expected power", expected);
            MyTelem.addData("power", robot.turret.getPower());
            MyTelem.addData("ticks", robot.turret.getTicks());
            MyTelem.addData("motor amps", robot.turret.turretMotor.getCurrent(CurrentUnit.AMPS));
            MyTelem.addData("kP", NewTurretStuffConstants.kP);
            MyTelem.addData("kD", NewTurretStuffConstants.kD);
            MyTelem.addData("kF", NewTurretStuffConstants.kF);
            MyTelem.addLine("change targetAngleTesting and the gains in Dashboard; amps that stay high while it sits still mean kF is too big");
            MyTelem.update();
        }
    }
}
