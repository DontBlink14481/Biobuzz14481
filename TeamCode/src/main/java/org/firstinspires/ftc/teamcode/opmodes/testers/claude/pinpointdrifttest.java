package org.firstinspires.ftc.teamcode.opmodes.testers.claude;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.seattlesolvers.solverslib.util.MathUtils;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.DashPose;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.HardwareConstants;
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
        DcMotorEx lf = motor(HardwareConstants.lf, DcMotorSimple.Direction.REVERSE);
        DcMotorEx lb = motor(HardwareConstants.lb, DcMotorSimple.Direction.REVERSE);
        DcMotorEx rf = motor(HardwareConstants.rf, DcMotorSimple.Direction.FORWARD);
        DcMotorEx rb = motor(HardwareConstants.rb, DcMotorSimple.Direction.FORWARD);
        MyTelem.update();
        waitForStart();

        Pose origin = start.pose(), last = origin;
        robot.follower.setPose(origin);
        double driven = 0, turned = 0;
        boolean wasA = false;
        while (opModeIsActive()) {
            if (gamepad1.a && !wasA) {
                origin = start.pose();
                last = origin;
                robot.follower.setPose(origin);
                driven = turned = 0;
            }
            wasA = gamepad1.a;
            boolean full = runShooterAndTurret;
            RobotStates.turretState = !full ? Turret.TurretState.DISABLED
                    : robot.turret.isHomed() ? Turret.TurretState.CONTINUOUS : Turret.TurretState.HOMING;
            RobotStates.shooterState = full ? Shooter.ShooterState.AUTO : Shooter.ShooterState.DISABLED;

            double scale = gamepad1.left_bumper ? slowSpeed : speed;
            double y = -gamepad1.left_stick_y, x = gamepad1.left_stick_x * 1.1, rx = gamepad1.right_stick_x;
            double d = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1) / scale;
            lf.setPower((y + x + rx) / d);
            lb.setPower((y - x + rx) / d);
            rf.setPower((y - x - rx) / d);
            rb.setPower((y + x - rx) / d);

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

    private DcMotorEx motor(String name, DcMotorSimple.Direction direction) {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return motor;
    }
}