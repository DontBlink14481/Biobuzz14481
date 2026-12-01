package org.firstinspires.ftc.teamcode.opmodes.prod;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.skeletonarmy.marrow.TimerEx;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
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
import org.firstinspires.ftc.teamcode.utils.constants.HardwareConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.ShooterConstants;

@Config
@TeleOp
public class Zero2 extends LinearOpMode {
    public static double parkTime = 5;
    private boolean manualHood = false;
    public static double driveExpo = 2, turnExpo = 3;
    public static boolean curvedDrive = false;
    public static double turnScale = 3;
    public static double hoodPos = (ShooterConstants.hoodMin + ShooterConstants.hoodMax) / 2;
    public Intake.ElementMode elementMode = Intake.ElementMode.DETECT;

    public static double curve(double input, double expo) {
        return Math.copySign(Math.pow(Math.abs(input), expo), input);
    }

    @Override
    public void runOpMode() {
        MyTelem.init(telemetry);
        TimerEx timer = new TimerEx(120);
        Robot robot = new Robot(hardwareMap, false);

        DcMotorEx lf = hardwareMap.get(DcMotorEx.class, HardwareConstants.lf);
        DcMotorEx rf = hardwareMap.get(DcMotorEx.class, HardwareConstants.rf);
        DcMotorEx lb = hardwareMap.get(DcMotorEx.class, HardwareConstants.lb);
        DcMotorEx rb = hardwareMap.get(DcMotorEx.class, HardwareConstants.rb);
        lf.setDirection(DcMotorSimple.Direction.REVERSE);
        lb.setDirection(DcMotorSimple.Direction.REVERSE);

        GamepadEx driver = new GamepadEx(gamepad1);
        GamepadEx operator=new GamepadEx(gamepad2);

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

        AllianceSelection allianceSelection = new AllianceSelection(this);
        while(opModeInInit()) {
            allianceSelection.update();
            MyTelem.addData("Alliance", Robot.alliance);
            MyTelem.update();
        }

        waitForStart();
        timer.start();
        while(opModeIsActive()) {
            double forward = -gamepad1.left_stick_y, strafe = -gamepad1.left_stick_x, turn = -gamepad1.right_stick_x;
            double max = Math.max(1, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
            lf.setPower((forward - strafe - turn) / max);
            rf.setPower((forward + strafe + turn) / max);
            lb.setPower((forward + strafe - turn) / max);
            rb.setPower((forward - strafe + turn) / max);

            MyTelem.addData("loop ms", Robot.loopMs);
            MyTelem.addData("Alliance", Robot.alliance);
            MyTelem.addData("pose", Robot.pose);
            MyTelem.addData("Goal", Robot.goal);
            MyTelem.addData("turret state", RobotStates.turretState);
            MyTelem.addData("turret angle", robot.turret.getAngle(AngleUnit.DEGREES));
            MyTelem.addData("target rpm", robot.shooter.getTargetRPM());
            MyTelem.addData("rpm", robot.shooter.getRPM());
            MyTelem.addData("at rpm", robot.shooter.atRPM());
            MyTelem.addData("shooter state", RobotStates.shooterState);
            MyTelem.addData("shot valid", robot.shooter.lastResult.valid);
            MyTelem.addData("hood mode", manualHood ? "MANUAL" : "AUTO");
            MyTelem.addData("manual hood pos", hoodPos);
            MyTelem.addData("element mode", elementMode);
            MyTelem.addData("nectar mode", robot.intake.inNectarMode());
            robot.update();
        }

        Turret.turretOffset = 0;
        robot.stop();
    }
}