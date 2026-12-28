package org.firstinspires.ftc.teamcode.opmodes.testers;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.Writes;
import org.firstinspires.ftc.teamcode.utils.constants.TurretConstants;

@Config
@TeleOp(name = "PosPerDeg Tester")
public class PosPerDegTester extends LinearOpMode {
    public static double angle = 90;
    public static double speed = 0.002;
    public static double pos = TurretConstants.forwardPos;

    @Override
    public void runOpMode() {
        MyTelem.init(telemetry);
        Servo left = hardwareMap.get(Servo.class, "turret1");
        Servo right = hardwareMap.get(Servo.class, "turret2");

        left.setDirection(Servo.Direction.REVERSE);
        right.setDirection(Servo.Direction.REVERSE);

        while(opModeIsActive()){
            Writes.position(left, pos);
            Writes.position(right, pos);

            MyTelem.addData("pos", pos);
            MyTelem.addData("angle", angle);
            MyTelem.addData("pos per deg", (pos - TurretConstants.forwardPos) / angle);
            MyTelem.addData("servo directions are wrong", Math.signum(pos - TurretConstants.forwardPos) == -1 ? "YES" : "NO");
        }


    }
}
