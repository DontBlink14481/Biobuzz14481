package org.firstinspires.ftc.teamcode.opmodes.prod;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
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
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.FlowerIntakeCommand;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.IntakeCommand;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.ShooterCommand;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.TurretCommand;
import org.firstinspires.ftc.teamcode.robot.subsystems.FlowerIntake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.AllianceSelection;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.ShooterConstants;

@Config
@TeleOp
public class Zero2Field extends LinearOpMode {
    public static double parkTime = 5;
    private boolean manualHood = false;
    public static double driveExpo = 2, turnExpo = 3;
    public static boolean curvedDrive = false;
    public static double turnScale = 3;
    public static double breakMs = 50;
    public static double hoodPos = (ShooterConstants.hoodMin + ShooterConstants.hoodMax) / 2;
    public Intake.ElementMode elementMode = Intake.ElementMode.DETECT;

    public static double curve(double input, double expo) {
        return Math.copySign(Math.pow(Math.abs(input), expo), input);
    }

    @Override
    public void runOpMode() {
        MyTelem.init(telemetry);
        TimerEx timer = new TimerEx(120);
        ElapsedTime brakeTimer = new ElapsedTime();
        Pose startPose = Robot.pose;
        Robot robot = new Robot(hardwareMap);

        GamepadEx driver = new GamepadEx(gamepad1);
        GamepadEx operator=new GamepadEx(gamepad2);

        Constants.drivetrainConfig.manualBrakeMode.set(true);

        RobotStates.shooterState = Shooter.ShooterState.RESTING;
        RobotStates.turretState = Turret.TurretState.CONTINUOUS;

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

        new Trigger(() -> isStarted() && operator.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.5)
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
                        new FlowerIntakeCommand(robot, FlowerIntake.FlowerIntakeState.ON),
                        new IntakeCommand(robot, Intake.IntakeState.IN)
                ))
                .whenReleased(new ParallelCommandGroup(
                        new FlowerIntakeCommand(robot, FlowerIntake.FlowerIntakeState.OFF),
                        new IntakeCommand(robot, Intake.IntakeState.OFF)
                ));
        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(() -> robot.follower.setPose(new Pose(Robot.pose.x(), Robot.pose.y(), Math.PI/2)));

        AllianceSelection allianceSelection = new AllianceSelection(this);
        while(opModeInInit()) {
            allianceSelection.update();
            MyTelem.addData("Alliance", Robot.alliance);
            MyTelem.update();
        }

        waitForStart();
        robot.follower.setPose(startPose);
        timer.start();
        while(opModeIsActive()) {
            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    robot.follower.pose().heading()
            );
            robot.follower.manual(powers);

            double forward = -gamepad1.left_stick_y, strafe = -gamepad1.left_stick_x, turn = -gamepad1.right_stick_x;
//            robot.follower.manual(forward, strafe, turn);
//            boolean stopped = forward == 0 && strafe == 0 && turn == 0;
//            if(!stopped)brakeTimer.reset();
            Constants.drivetrainConfig.manualBrakeMode.set(true);


            MyTelem.addData("loop ms", Robot.loopMs);
            MyTelem.addData("pose", Robot.pose);
            MyTelem.addData("target rpm", robot.shooter.getTargetRPM());
            MyTelem.addData("at rpm", robot.shooter.atRPM());
            MyTelem.addData("nectar mode", robot.intake.inNectarMode());
            robot.update();
        }

        Turret.turretOffset = 0;
        robot.stop();
    }
}