package org.firstinspires.ftc.teamcode.opmodes.testers.claude;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;

@TeleOp(name = "CR Turret 1 Spin")
public class CRTurretSpinTest extends LinearOpMode {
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

        int minTicksPerTurn = 1000;
        ElapsedTime timer = new ElapsedTime();
        boolean wasPressed = robot.turret.limitPressed();
        int startTicks = robot.turret.getTicks(), lastTicks = startTicks;
        int presses = 0, firstPressTicks = 0, lastPressTicks = 0, lastRiseTicks = 0;
        int zoneTicks = 0, minRegionTicks = Integer.MAX_VALUE, maxStepTicks = 0;
        double firstPressSec = 0, lastPressSec = 0;

        while (opModeIsActive()) {
            robot.clearBulkCache();
            robot.updatePose();
            robot.turret.setPower(NewTurretStuffConstants.homePower);

            int ticks = robot.turret.getTicks();
            boolean pressed = robot.turret.limitPressed();
            if (timer.seconds() > 0.5) maxStepTicks = Math.max(maxStepTicks, Math.abs(ticks - lastTicks));
            lastTicks = ticks;

            if (pressed && !wasPressed) {
                lastRiseTicks = ticks;
                if (presses == 0 || Math.abs(ticks - lastPressTicks) > minTicksPerTurn) {
                    if (presses == 0) {
                        firstPressTicks = ticks;
                        firstPressSec = timer.seconds();
                    }
                    lastPressTicks = ticks;
                    lastPressSec = timer.seconds();
                    presses++;
                }
            }
            if (!pressed && wasPressed && presses > 0) {
                minRegionTicks = Math.min(minRegionTicks, Math.abs(ticks - lastRiseTicks));
                zoneTicks = Math.abs(ticks - lastPressTicks);
            }
            wasPressed = pressed;

            int turns = presses - 1;
            double ticksPerTurn = turns > 0 ? (double) (lastPressTicks - firstPressTicks) / turns : 0;
            double degPerTick = turns > 0 ? 360 / Math.abs(ticksPerTurn) : NewTurretStuffConstants.ticksToDeg;
            double sign = Math.signum(turns > 0 ? ticksPerTurn : ticks - startTicks);
            boolean regionSeen = minRegionTicks != Integer.MAX_VALUE;

            MyTelem.addData("limit pressed", pressed);
            MyTelem.addData("full turns seen", Math.max(turns, 0));
            if (turns > 0) {
                MyTelem.addData("set ticksToDeg to", degPerTick);
                MyTelem.addData("encoder counts per turn (4096 or 1024)", Math.abs(ticksPerTurn) * 28 / 103);
                MyTelem.addData("set homeTimeoutMs to at least", Math.ceil(1.2 * (lastPressSec - firstPressSec) / turns) * 1000);
            } else {
                MyTelem.addLine("wait for one full turn");
            }
            MyTelem.addData("if it spins left (counterclockwise from above), set encoderSign to", sign);
            MyTelem.addData("if it spins right, set encoderSign to", -sign);
            MyTelem.addData("whole switch zone deg", zoneTicks * degPerTick);
            MyTelem.addData("narrowest pressed spot deg", regionSeen ? minRegionTicks * degPerTick : 0);
            MyTelem.addData("most deg moved in one loop", maxStepTicks * degPerTick);
            MyTelem.addData("homePower ok", !regionSeen ? "wait" : maxStepTicks < minRegionTicks ? "yes" : "no: it can skip part of the switch, lower homePower");
            MyTelem.update();
        }
    }
}
