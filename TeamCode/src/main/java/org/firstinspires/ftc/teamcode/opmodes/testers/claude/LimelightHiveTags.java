package org.firstinspires.ftc.teamcode.opmodes.testers.claude;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.utils.DashPose;
import org.firstinspires.ftc.teamcode.utils.MyTelem;

@Config
@TeleOp(name = "Limelight Hive Tags")
public class LimelightHiveTags extends LinearOpMode {

    public static int alliance = 0;
    public static DashPose pose = new DashPose(0, 0, 0);

    public void runOpMode() {
        MyTelem.init(telemetry);
        Robot robot = new Robot(hardwareMap, false);
        waitForStart();

        while (opModeIsActive()) {
            Robot.alliance = Robot.Alliance.values()[alliance];
            Robot.pose = pose.pose();

            robot.limelight.periodic();

            MyTelem.addData("Pipeline", robot.limelight.limelight.getStatus().getPipelineIndex());
            MyTelem.addData("Alliance", Robot.alliance);
            MyTelem.addData("Hive", robot.limelight.hives[Robot.alliance.ordinal()].up);
            MyTelem.addData("Ms Since Last Seen", robot.limelight.hives[Robot.alliance.ordinal()].lastSeenMs());
            MyTelem.addData("Tags", robot.limelight.limelight.getLatestResult().getFiducialResults().size());
            MyTelem.update();
        }
        robot.stop();
    }
}
