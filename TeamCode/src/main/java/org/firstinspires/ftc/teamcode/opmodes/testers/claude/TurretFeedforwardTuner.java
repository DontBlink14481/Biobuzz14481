package org.firstinspires.ftc.teamcode.opmodes.testers.claude;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants;

/** Spins the turret each way at two powers and fits power = kS + kV * speed. Both powers have to move it. */
@Config
@TeleOp(name = "Motor Turret 3 Feedforward")
public class TurretFeedforwardTuner extends LinearOpMode {
    public static double lowPower = 0.35, highPower = 0.6, spinMs = 600;

    @Override
    public void runOpMode() {
        MyTelem.init(telemetry);
        Robot robot = new Robot(hardwareMap, false);
        waitForStart();
        // alternate directions so the turret never winds up more than one spin's worth
        double low = (speed(robot, lowPower) + speed(robot, -lowPower)) / 2;
        double high = (speed(robot, highPower) + speed(robot, -highPower)) / 2;
        double kV = (highPower - lowPower) / (high - low), kS = lowPower - kV * low;
        while (opModeIsActive()) {
            MyTelem.addLine("put these in NewTurretStuffConstants");
            MyTelem.addData("kV", kV);
            MyTelem.addData("kS", kS);
            MyTelem.addData("speed at low / high power (rad/s)", low + " / " + high);
            MyTelem.update();
        }
    }

    // turret speed in rad/s over the second half of a spin, once it's up to speed
    private double speed(Robot robot, double power) {
        robot.turret.setPower(power);
        sleep(Math.round(spinMs / 2));
        robot.clearBulkCache();
        int start = robot.turret.getTicks();
        sleep(Math.round(spinMs / 2));
        robot.clearBulkCache();
        double degrees = Math.abs(robot.turret.getTicks() - start) * NewTurretStuffConstants.ticksToDeg;
        robot.turret.setPower(0);
        sleep(400);
        return Math.toRadians(degrees) / (spinMs / 2000);
    }
}
