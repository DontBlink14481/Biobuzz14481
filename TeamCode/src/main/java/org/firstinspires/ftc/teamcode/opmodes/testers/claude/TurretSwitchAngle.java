package org.firstinspires.ftc.teamcode.opmodes.testers.claude;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants;

/**
 * Finds NewTurretStuffConstants.switchDeg. Point the turret straight forward, press start, then turn it by hand
 * the way homing spins (the way the angle goes up) until the switch clicks.
 * Gamepad 1 A: point it forward again first, then it spins at homePower to the switch like real homing does,
 * which shows how much later homing sees the switch at full speed.
 */
@TeleOp(name = "Motor Turret 4 Switch Angle")
public class TurretSwitchAngle extends LinearOpMode {

    @Override
    public void runOpMode() {
        MyTelem.init(telemetry);
        Robot robot = new Robot(hardwareMap, false);
        robot.turret.turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // easy to turn by hand
        MyTelem.addLine("point the turret straight forward, then press start");
        MyTelem.update();
        waitForStart();

        robot.clearBulkCache();
        int forward = robot.turret.getTicks();
        boolean wasPressed = robot.turret.limitPressed(), spinning = false;
        double lastDeg = 0, handDeg = Double.NaN, otherWayDeg = Double.NaN, homingDeg = Double.NaN;
        ElapsedTime spinTimer = new ElapsedTime();

        while (opModeIsActive()) {
            robot.clearBulkCache();
            if (gamepad1.a && !spinning) {
                forward = robot.turret.getTicks();
                lastDeg = 0;
                spinning = true;
                spinTimer.reset();
            }
            double deg = NewTurretStuffConstants.encoderSign * (robot.turret.getTicks() - forward) * NewTurretStuffConstants.ticksToDeg;
            boolean pressed = robot.turret.limitPressed();
            if (pressed && !wasPressed) {
                if (spinning) homingDeg = AngleUnit.normalizeDegrees(deg);
                else if (deg >= lastDeg) handDeg = AngleUnit.normalizeDegrees(deg);
                else otherWayDeg = AngleUnit.normalizeDegrees(deg);
                spinning = false;
            }
            if (spinning && spinTimer.milliseconds() > NewTurretStuffConstants.homeTimeoutMs) spinning = false;
            robot.turret.setPower(spinning ? NewTurretStuffConstants.homePower : 0);
            wasPressed = pressed;
            lastDeg = deg;

            MyTelem.addData("angle from forward (deg)", AngleUnit.normalizeDegrees(deg));
            MyTelem.addData("switch pressed", pressed);
            MyTelem.addData("switchDeg, by hand the homing way (use this)", handDeg);
            MyTelem.addData("switch turning the other way", otherWayDeg);
            MyTelem.addData("switch during a homing-speed spin (A)", homingDeg);
            MyTelem.addLine("if the homing-speed number is more than ~1 deg past the hand one, use it instead, or lower homePower");
            MyTelem.update();
        }
        robot.turret.setPower(0);
        robot.turret.turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }
}
