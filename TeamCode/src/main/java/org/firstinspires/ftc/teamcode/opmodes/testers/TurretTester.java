package org.firstinspires.ftc.teamcode.opmodes.testers;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.ShooterCommand;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.RobotConstants;

@Config
@TeleOp(name = "TurretTester")
public class TurretTester extends LinearOpMode {
    public static boolean auto = true;
    public static double position = 0.5;

    @Override
    public void runOpMode() {
        MyTelem.init(telemetry);
        Robot robot = new Robot(hardwareMap);
        RobotStates.turretState = Turret.TurretState.OFF;
        robot.turret.periodic();
        robot.follower.setPose(RobotConstants.centerPose.pose());
        new ShooterCommand(robot, Shooter.ShooterState.OFF).schedule();

        waitForStart();

        while (opModeIsActive()) {
//            Robot.pose = new Pose(x, y, Math.toRadians(headingDeg));
//            Robot.robotZone.setPosition(Robot.pose.x(), Robot.pose.y());
//            Robot.robotZone.setRotation(Robot.pose.heading());
//            Robot.updateGoal();

            RobotStates.turretState = auto
                    ? Turret.TurretState.SET : Turret.TurretState.MANUAL;
            if (!auto) {
                robot.turret.setManualPosition(position);
            }

            MyTelem.addData("enabled", auto);

            robot.update();
            idle();
        }

    }
}
