package org.firstinspires.ftc.teamcode.opmodes.testers.claude;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.utils.MyTelem;

@TeleOp(name = "Limelight Hive Tags")
public class LimelightHiveTags extends LinearOpMode {
    public void runOpMode() {
        MyTelem.init(telemetry);
        Robot robot = new Robot(hardwareMap, false);
        waitForStart();

        while (opModeIsActive()) {
            robot.limelight.periodic();
            for (Limelight.CellState cell : Limelight.CellState.values()) {
                if (!robot.limelight.sees(cell))
                    continue;

                MyTelem.addData(cell.name() + " height", robot.limelight.getHeight(cell));
                MyTelem.addData(cell.name() + " up", robot.limelight.isUp(cell));

            }
            MyTelem.update();
        }
        robot.stop();
    }
}
