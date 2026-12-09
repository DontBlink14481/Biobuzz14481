package org.firstinspires.ftc.teamcode.opmodes.prod;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.skeletonarmy.marrow.TimerEx;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.commands.botcommands.IntakeForTimeCommand;
import org.firstinspires.ftc.teamcode.robot.commands.botcommands.ShootCommand;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.FlowerCommand;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.IntakeCommand;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.ShooterCommand;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.TurretCommand;
import org.firstinspires.ftc.teamcode.robot.subsystems.Flower;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.AllianceSelection;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.Writes;
import org.firstinspires.ftc.teamcode.utils.constants.HardwareConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants;
import org.firstinspires.ftc.teamcode.utils.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotConstants;

@Config
@TeleOp
public class SrikarTele extends LinearOpMode {
    public static double parkTime = 5;
    private boolean manualHood = false;
    public static double driveExpo = 2, turnExpo = 3;
    public static boolean curvedDrive = false;
    public static double turnScale = 3;
    public static double breakMs = 50;
    public static double deadzone = 0.05;
    public static double hoodPos = (ShooterConstants.hoodMin + ShooterConstants.hoodMax) / 2;
    public Intake.ElementMode elementMode = Intake.ElementMode.DETECT;

    public static double curve(double input, double expo) {
        return Math.copySign(Math.pow(Math.abs(input), expo), input);
    }

    public static double deadzone(double input) {
        return Math.abs(input) < deadzone ? 0 : input;
    }

    @Override
    public void runOpMode() {
        MyTelem.init(telemetry);
        TimerEx timer = new TimerEx(120);
        ElapsedTime brakeTimer = new ElapsedTime();
        Pose startPose = Robot.pose;
        Robot robot = new Robot(hardwareMap);
        Robot.pose = RobotConstants.startPose.pose();
        robot.follower.setPose(RobotConstants.startPose.pose());
        DcMotorEx lf = hardwareMap.get(DcMotorEx.class, HardwareConstants.lf);
        DcMotorEx lb = hardwareMap.get(DcMotorEx.class, HardwareConstants.lb);
        DcMotorEx rf = hardwareMap.get(DcMotorEx.class, HardwareConstants.rf);
        DcMotorEx rb = hardwareMap.get(DcMotorEx.class, HardwareConstants.rb);

        lf.setDirection(DcMotorSimple.Direction.REVERSE);
        lb.setDirection(DcMotorSimple.Direction.REVERSE);
        rf.setDirection(DcMotorSimple.Direction.FORWARD);
        rb.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotorEx motor : new DcMotorEx[]{lf, lb, rf, rb}) motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        GamepadEx driver = new GamepadEx(gamepad1);
        GamepadEx operator=new GamepadEx(gamepad2);

        Constants.drivetrainConfig.manualBrakeMode.set(true);

        RobotStates.shooterState = Shooter.ShooterState.RESTING;
        if (NewTurretStuffConstants.noLimit) {
            robot.turret.zeroForward();
            RobotStates.turretState = Turret.TurretState.CONTINUOUS;
        } else {
            RobotStates.turretState = Turret.TurretState.HOMING;
        }

        operator.getGamepadButton(GamepadKeys.Button.SQUARE).whenPressed(
                new SequentialCommandGroup(
                        new IntakeForTimeCommand(robot, 500, true)
                )
        );

        operator.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(new IntakeCommand(robot, Intake.IntakeState.IN))
                .whenReleased(new IntakeCommand(robot, Intake.IntakeState.OFF));
        operator.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whenPressed(new IntakeCommand(robot, Intake.IntakeState.OUT))
                .whenReleased(new IntakeCommand(robot, Intake.IntakeState.OFF));

        new Trigger(() -> isStarted() && robot.turret.isHomed() && operator.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.5)
                .whenActive(new TurretCommand(robot, Turret.TurretState.CONTINUOUS))
                .whenInactive(new TurretCommand(robot, Turret.TurretState.CENTER));

        operator.getGamepadButton(GamepadKeys.Button.CROSS)
                .whenPressed(
                        new ParallelCommandGroup(
                                new ShooterCommand(robot, Shooter.ShooterState.AUTO),
                                new ShootCommand(robot)
                        )
                )
                .whenReleased(new ParallelCommandGroup(
                        new ShooterCommand(robot, Shooter.ShooterState.RESTING),
                        new IntakeCommand(robot, Intake.IntakeState.OFF)
                ));

        operator.getGamepadButton(GamepadKeys.Button.TRIANGLE)
                .whenPressed(new InstantCommand(() -> manualHood=!manualHood));

        operator.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(() -> Turret.turretOffset--);

        operator.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(() -> Turret.turretOffset++);

        driver.getGamepadButton(GamepadKeys.Button.RIGHT_STICK_BUTTON)
                .whenPressed(new ParallelCommandGroup(
                        new FlowerCommand(robot, Flower.FlowerState.ON),
                        new IntakeCommand(robot, Intake.IntakeState.IN)
                ))
                .whenReleased(new ParallelCommandGroup(
                        new FlowerCommand(robot, Flower.FlowerState.OFF),
                        new IntakeCommand(robot, Intake.IntakeState.OFF)
                ));
        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(() -> robot.follower.setPose(RobotConstants.startPose.pose()));

        AllianceSelection allianceSelection = new AllianceSelection(this);
        while(opModeInInit()) {
            allianceSelection.update();

            robot.clearBulkCache();
            robot.updatePose();
            robot.turret.periodic();
            if (RobotStates.turretState == Turret.TurretState.HOMING && robot.turret.isHomed()) RobotStates.turretState = Turret.TurretState.CONTINUOUS;

            MyTelem.addData("Alliance", Robot.alliance);
            MyTelem.addData("Turret homed", robot.turret.isHomed());
            MyTelem.update();
        }

        waitForStart();
//        robot.follower.setPose(startPose);
        MyTelem.intervalMs = 100;
        timer.start();
        while(opModeIsActive()) {
            double y = deadzone(-gamepad1.left_stick_y), x = deadzone(gamepad1.left_stick_x), rx = deadzone(gamepad1.right_stick_x);

            double heading = robot.follower.pose().heading();
            double rotX = (x * Math.cos(-heading) - y * Math.sin(-heading)) * 1.1;
            double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);
            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);

            Writes.power(lf, (rotY + rotX + rx) / denominator);
            Writes.power(lb, (rotY - rotX + rx) / denominator);
            Writes.power(rf, (rotY - rotX - rx) / denominator);
            Writes.power(rb, (rotY + rotX - rx) / denominator);


            MyTelem.addData("loop ms", Robot.loopMs);
            MyTelem.addData("pose", Robot.pose);
            MyTelem.addData("target rpm", robot.shooter.getTargetRPM());
            MyTelem.addData("at rpm", robot.shooter.atRPM());
            MyTelem.addData("nectar mode", robot.intake.inNectarMode());
            MyTelem.addData("turret target", Math.toDegrees(robot.turret.getTargetAngle()));
            MyTelem.addData("turret angle", Math.toDegrees(robot.turret.getAngle()));
            MyTelem.addData("turret power", robot.turret.getPower());
            robot.update();
            if (RobotStates.turretState == Turret.TurretState.HOMING && robot.turret.isHomed()) RobotStates.turretState = Turret.TurretState.CONTINUOUS;
        }

        Turret.turretOffset = 0;
        robot.stop();
    }
}