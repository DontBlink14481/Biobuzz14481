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

@Config
@TeleOp(name = "Motor Turret 1 Calibrate")
public class MotorTurretCalibrate extends LinearOpMode {
    public static double minTurnMs = 500, timeoutMs = 20000;

    public void runOpMode() {
        MyTelem.init(telemetry);
        if (!RobotStates.CRTurret) {
            MyTelem.addLine("CRTurret is false: set it true in RobotStates, then restart this OpMode");
            MyTelem.update();
            waitForStart();
            return;
        }
        Robot robot = new Robot(hardwareMap);
        MyTelem.addLine("press start: the turret spins at homePower for one full turn, then homes and faces forward");
        MyTelem.update();
        waitForStart();

        ElapsedTime timer = new ElapsedTime();
        boolean wasPressed = robot.turret.limitPressed();
        int startTicks = robot.turret.getTicks(), firstTicks = 0, presses = 0;
        double firstMs = 0, lastPressMs = -minTurnMs, ticksPerTurn = 0, turnSec = 0;

        while (opModeIsActive() && presses < 2 && timer.milliseconds() < timeoutMs) {
            robot.clearBulkCache();
            robot.turret.setPower(NewTurretStuffConstants.homePower);
            int ticks = robot.turret.getTicks();
            boolean pressed = robot.turret.limitPressed();
            // the switch can trigger twice inside its zone, so ignore a press right after the last one
            if (pressed && !wasPressed && timer.milliseconds() - lastPressMs > minTurnMs) {
                if (presses == 0) {
                    firstTicks = ticks;
                    firstMs = timer.milliseconds();
                } else {
                    ticksPerTurn = ticks - firstTicks;
                    turnSec = (timer.milliseconds() - firstMs) / 1000;
                }
                presses++;
                lastPressMs = timer.milliseconds();
            }
            wasPressed = pressed;

            MyTelem.addLine("spinning, watch which way it turns");
            MyTelem.addData("switch presses", presses);
            MyTelem.addData("ticks moved", ticks - startTicks);
            MyTelem.update();
        }
        robot.turret.setPower(0);

        if (presses < 2) {
            while (opModeIsActive()) {
                MyTelem.addLine("didn't see the switch twice: check the switch wiring or raise homePower");
                MyTelem.addData("switch presses", presses);
                MyTelem.addData("limit pressed now", robot.turret.limitPressed());
                MyTelem.update();
                robot.clearBulkCache();
            }
            return;
        }

        // positive power has to make the angle go up, so the sign follows the ticks
        double ticksToDeg = 360 / Math.abs(ticksPerTurn);
        double encoderSign = Math.signum(ticksPerTurn);
        NewTurretStuffConstants.ticksToDeg = ticksToDeg;
        NewTurretStuffConstants.encoderSign = encoderSign;

        RobotStates.turretState = Turret.TurretState.HOMING;
        while (opModeIsActive()) {
            robot.clearBulkCache();
            robot.updatePose();
            robot.turret.periodic();
            if (RobotStates.turretState == Turret.TurretState.HOMING && robot.turret.isHomed()) {
                RobotStates.turretState = Turret.TurretState.CENTER;
            }

            MyTelem.addLine("put these in NewTurretStuffConstants:");
            MyTelem.addData("ticksToDeg", ticksToDeg);
            MyTelem.addData("encoderSign", encoderSign);
            MyTelem.addData("homeTimeoutMs at least", Math.ceil(1.2 * turnSec) * 1000);
            MyTelem.addLine("it has to spin counterclockwise from above; if it spun clockwise, set the turret motor to FORWARD in Turret and run this again");
            MyTelem.addData("ticks per turret turn", Math.abs(ticksPerTurn));
            MyTelem.addData("homed", robot.turret.isHomed());
            MyTelem.addData("angle deg (should be 0 and facing forward)", robot.turret.getAngle(AngleUnit.DEGREES));
            MyTelem.update();
        }
    }
}
