package org.firstinspires.ftc.teamcode.opmodes.testers.claude;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;

@TeleOp(name = "CR Turret 2 Forward")
public class CRTurretForwardTest extends LinearOpMode {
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

        RobotStates.turretState = Turret.TurretState.HOMING;
        while (opModeIsActive()) {
            robot.update();
            if (RobotStates.turretState == Turret.TurretState.HOMING) {
                MyTelem.addLine("homing, wait");
                if (robot.turret.isHomed()) RobotStates.turretState = Turret.TurretState.CENTER;
                continue;
            }
            double angle = robot.turret.getAngle(AngleUnit.DEGREES);
            MyTelem.addLine("change switchDeg on the dashboard until the turret points straight forward: raise it if the turret points left, lower it if it points right");
            MyTelem.addData("switchDeg now", NewTurretStuffConstants.switchDeg);
            MyTelem.addData("angle deg", angle);
            MyTelem.addData("once it points straight forward, put this in the code", AngleUnit.normalizeDegrees(NewTurretStuffConstants.switchDeg - angle));
        }
    }
}
