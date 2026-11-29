package org.firstinspires.ftc.teamcode.opmodes.testers;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.hardware.motors.CRServoEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.HardwareConstants;
import org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.TurretConstants;

@Config
@TeleOp(name = "CR Turret Servo Tester")
public class CRTurretServoTester extends LinearOpMode {
    public static double angle = 90;
    public static boolean calibrate = true;
    public static double calibDeg = 180;
    public static double jogPower = 0.2;
    public void runOpMode() {
        MyTelem.init(telemetry);
        Robot robot = new Robot(hardwareMap);
        RobotStates.turretState = Turret.TurretState.OFF;

        int startTicks = 0;
        boolean lastCross = false;

        waitForStart();
        while (opModeIsActive()) {
            if (calibrate) {
                RobotStates.turretState = Turret.TurretState.OFF;
                if (gamepad1.cross && !lastCross) startTicks = robot.turret.getTicks();
                lastCross = gamepad1.cross;

                int delta = robot.turret.getTicks() - startTicks;
                // ticksToDeg = degrees turned / ticks counted
                MyTelem.addData("ticks", robot.turret.getTicks());
                MyTelem.addData("ticks since CROSS", delta);
                MyTelem.addData("measured ticksToDeg", delta == 0 ? 0 : calibDeg / Math.abs(delta));
                MyTelem.addData("current ticksToDeg", NewTurretStuffConstants.ticksToDeg);
                MyTelem.addData("expected ticks for calibDeg", calibDeg / NewTurretStuffConstants.ticksToDeg);
                MyTelem.addData("sign check", "turn left: ticks * encoderSign should go up");
            } else {
                TurretConstants.targetAngleTesting = angle;
                RobotStates.turretState = robot.turret.isHomed() ? Turret.TurretState.TUNING : Turret.TurretState.HOMING;
            }

            MyTelem.addData("homed", robot.turret.isHomed());
            MyTelem.addData("limit pressed", robot.turret.limitPressed());
            MyTelem.addData("target deg", angle);
            MyTelem.addData("angle deg", robot.turret.getAngle(AngleUnit.DEGREES));
            robot.update();
            if (calibrate) robot.turret.setPower(-gamepad1.left_stick_x * jogPower);
        }
    }
}
