package org.firstinspires.ftc.teamcode.opmodes.testers.claude;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.util.MathUtils;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.DashPose;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;


@Config
@TeleOp(name = " Drift Test")
public class pinpointdrifttest extends LinearOpMode {
    public static double speed = 0.7, slowSpeed = 0.25;
    public static boolean runShooterAndTurret = false;
    public static DashPose start = new DashPose(RobotConstants.resetPose.x, RobotConstants.resetPose.y, RobotConstants.resetPose.headingDeg);

    @Override
    public void runOpMode() {
        MyTelem.init(telemetry);
        Robot robot = new Robot(hardwareMap, true);
        if (NewTurretStuffConstants.noLimit) robot.turret.zeroForward();
        robot.drive.initManual(false); // Write every sample, including small power changes.
        MyTelem.update();
        waitForStart();

        Pose origin = start.pose(), last = origin;
        robot.setPose(origin);
        double driven = 0, turned = 0;
        boolean wasA = false;
        while (opModeIsActive()) {
            if (gamepad1.a && !wasA) {
                origin = start.pose();
                last = origin;
                robot.setPose(origin);
                driven = turned = 0;
            }
            wasA = gamepad1.a;
            boolean full = runShooterAndTurret;
            RobotStates.turretState = !full ? Turret.TurretState.DISABLED
                    : robot.turret.isHomed() ? Turret.TurretState.CONTINUOUS : Turret.TurretState.HOMING;
            RobotStates.shooterState = full ? Shooter.ShooterState.AUTO : Shooter.ShooterState.DISABLED;

            double scale = gamepad1.left_bumper ? slowSpeed : speed;
            robot.drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x,
                    gamepad1.right_stick_x, scale);

            double off = Math.hypot(Robot.pose.x() - origin.x(), Robot.pose.y() - origin.y());
            double headingOff = Math.toDegrees(MathUtils.normalizeRadians(Robot.pose.heading() - origin.heading(), false));
            MyTelem.addData("shooter and turret", full ? "running" : "off");
            MyTelem.addData("driven (in) / turned (turns)", String.format("%.0f / %.1f", driven, Math.toDegrees(turned) / 360));
            MyTelem.addData("back on the mark: off by (in)", String.format("%.2f", off));
            MyTelem.addData("back on the mark: heading off (deg)", String.format("%.2f", headingOff));
            MyTelem.addData("position drift per 100 in driven", driven > 20 ? String.format("%.2f in", off / driven * 100) : "drive more");
            MyTelem.addData("heading drift per 10 turns", turned > Math.PI ? String.format("%.2f deg", headingOff / (Math.toDegrees(turned) / 3600)) : "turn more");

            robot.update();
            Pose pose = Robot.pose;
            driven += Math.hypot(pose.x() - last.x(), pose.y() - last.y());
            turned += Math.abs(MathUtils.normalizeRadians(pose.heading() - last.heading(), false));
            last = pose;
        }
        robot.stop();
    }
}