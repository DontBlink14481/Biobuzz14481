package org.firstinspires.ftc.teamcode.opmodes.prod;

import static org.firstinspires.ftc.teamcode.robot.subsystems.Shooter.ShooterState.AUTO;
import static org.firstinspires.ftc.teamcode.robot.subsystems.Shooter.ShooterState.RESTING;
import static org.firstinspires.ftc.teamcode.utils.constants.AutoConstants.AutoFollowConstants.*;
import static org.firstinspires.ftc.teamcode.utils.constants.AutoConstants.SidPoses.*;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.skeletonarmy.marrow.TimerEx;
import com.skeletonarmy.marrow.prompts.Prompter;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.commands.botcommands.FollowCommand;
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
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;

@Config
@Autonomous(preselectTeleOp = "Zero2")
public class SidThreeTip extends OpMode {

    TimerEx timer;

    Robot robot;

    AllianceSelection allianceSelection;
    Prompter prompter;

    Command auto;
    public static int shotCount = 4;
    boolean tipped;

    public static long parkThresholdMs = 2000;
    public static long tipThresholdMs = 4500;

    @Override
    public void init() {
        MyTelem.init(telemetry);

        auto = null;
        tipped = false;
        timer = new TimerEx(30);
        robot = new Robot(hardwareMap);
        robot.follower.setPose(start.pose());

        RobotStates.shooterState = Shooter.ShooterState.AUTO;
        RobotStates.flowerState = Flower.FlowerState.OFF;

        robot.intake.setElementMode(Intake.ElementMode.POLLEN);
//        Constants.foresightConfig.brakeAggression.set(0.8);

        prompter = new Prompter(this);
        allianceSelection = new AllianceSelection(this, prompter);
        RobotStates.turretState = RobotStates.CRTurret ? Turret.TurretState.HOMING : Turret.TurretState.RIGHTSIDE;
    }

    @Override
    public void init_loop() {
        allianceSelection.update();
        if (auto == null && prompter.isCompleted()) auto = buildAuto();

        robot.clearBulkCache();
        robot.updatePose();
        robot.turret.periodic();
        if (RobotStates.turretState == Turret.TurretState.HOMING && robot.turret.isHomed()) RobotStates.turretState = Turret.TurretState.RIGHTSIDE;

        MyTelem.addData("Pose", Robot.pose);
        MyTelem.addData("Alliance", Robot.alliance);
        if (RobotStates.CRTurret) MyTelem.addData("Turret homed", robot.turret.isHomed());
        MyTelem.update();
    }

    @Override
    public void start() {
        if (auto == null) auto = buildAuto();

//        new ParallelCommandGroup(

        auto.schedule();
//            new RunCommand(() -> robot.update())
//        )*/.schedule();

        timer.start();
    }

    @Override
    public void loop() {
        MyTelem.addData("Pose", Robot.pose);
        MyTelem.addData("Alliance", Robot.alliance);
        MyTelem.addData("TIME LEFT", timer.getRemaining());

        robot.update();
    }

    @Override
    public void stop() {
        robot.stop();
    }

    public static class Sid {
        public static Path path1() {
            return Paths.line(truestart.pose(), point1.pose()).constant(point1.pose());
        }

        public static Path path2() {
            return Paths.curve(point1.pose(), point2Control1.pose(), point2Control2.pose(), point2.pose())
                    .heading(Interpolator.piecewise()
                            .until(0.05, Interpolator.constant(point1.pose()))
                            .until(0.25, Interpolator.linear(point1.pose(), point2.pose()))
                            .until(1, Interpolator.constant(point2.pose().heading())))
                    .with(longerPathBraking());
        }

        public static Path path3() {
            return Paths.line(point2.pose(), point3.pose()).constant(point3.pose());
        }

        public static Path path4() {
            return Paths.curve(point3.pose(), point4Control1.pose(),
                    point4Control2.pose(), point4.pose())
                    .heading(Interpolator.piecewise()
                            .until(0.2, Interpolator.constant(point3.pose()))
                            .until(0.5, Interpolator.linear(point3.pose(), point4.pose(point4.headingDeg + 360)))
                            .until(1, Interpolator.constant(point4.pose())));
        }

        public static Path path5() {
            return Paths.line(point4.pose(), point5.pose())
                    .constant(point5.pose())
                    .with(longPathBraking());
        }

        public static Path path6() {
            return Paths.line(point5.pose(), point6.pose())
                    .constant(point6.pose())
                    .with(longPathBraking());
        }

        public static Path path7() {
            return Paths.curve(point6.pose(), point7Control1.pose(), point7.pose()).tangent();
        }

        public static Path alternatePath6And7() {
            return Paths.path(
                    Paths.line(point5.pose(), alternatePoint6.pose()).constant(alternatePoint6.pose()),
                    Paths.curve(alternatePoint6.pose(), alternatePoint7Control.pose(),
                            point7Control1.pose(), point7.pose()).tangent()
            ).with(longPathBraking());
        }

        public static Path path8() {
            return Paths.line(point7.pose(), returnShot.pose())
                    .linear(point7.pose(), returnShot.pose());
        }

        public static Path path9() {
            return Paths.line(returnShot.pose(), point8.pose())
                    .constant(point8.pose());
        }

        public static Path path10() {
            return Paths.line(point8.pose(), point10.pose()).tangent();
        }

        public static Path park() {
            return Paths.path(path9(), path10()).tangent();
        }
    }

    boolean checkSecondTip() {
        if (!robot.limelight.exists()) return true;

        tipped = robot.limelight.isDown();
        return tipped;
    }

    Command buildAuto() {
        return new SequentialCommandGroup(
                new TurretCommand(robot, Turret.TurretState.SET),
                new WaitCommand(firstShotWaitMs),
                ShootCommand.andIntake(robot, shotCount),
                new FollowCommand(robot, Paths.line(Robot.pose, point1.pose()).constant(point1.pose()), cornerTimeoutMs),
                new FollowCommand(robot, Sid.path2(), longPathTimeoutMs),
                new WaitCommand(500),
//                new ParallelCommandGroup(
                new FlowerCommand(robot, Flower.FlowerState.ON),
                new ShootCommand(robot, shotCount),
//                new WaitCommand(500),
                new FollowCommand(robot, Sid.path3(), pathTimeoutMs),
                ShootCommand.andIntake(robot, shotCount),
//                        new FlowerCommand(robot, Flower.FlowerState.ON)
//                ),
//                new FollowCommand(robot, Sid.path3(), pathTimeoutMs),
//                ShootCommand.andIntake(robot, shotCount),
                new FollowCommand(robot, Sid.path4(), longPathTimeoutMs).withFlowerOff(),
                new ParallelCommandGroup(
                        new SequentialCommandGroup(
                                new WaitCommand(500),
                                new IntakeCommand(robot, Intake.IntakeState.OFF)
                        ),
                        new FollowCommand(robot, Sid.path5(), longPathTimeoutMs).withFlowerOn()
                ),
                new ConditionalCommand(
                        new SequentialCommandGroup(
                                new FollowCommand(robot, Sid.path6(), longPathTimeoutMs),
                                new ShootCommand(robot, shotCount),
                                new FollowCommand(robot, Sid.path7(), pathTimeoutMs).withFlowerOn()
                        ),
                        new SequentialCommandGroup(
                                new WaitCommand(250),
                                new ShootCommand(robot, shotCount),
                                new FollowCommand(robot, Sid.alternatePath6And7(), longPathTimeoutMs).withFlowerOn()
                        ),
                        this::checkSecondTip
                ),
                new IntakeForTimeCommand(robot, flowerIntakeMs),
                new FollowCommand(robot, Sid.path8(), pathTimeoutMs),
                new ConditionalCommand(
                    new SequentialCommandGroup(
                        new ShootCommand(robot, shotCount),
                        new FollowCommand(robot, Sid.park(), longPathTimeoutMs).withFlowerOff()
                    ),
                    new FollowCommand(robot, Paths.line(Robot.pose, point10.pose()).linear(Robot.pose, point10.pose()), parkThresholdMs).withFlowerOff(),
                    () -> (checkSecondTip() && (tipThresholdMs) > timer.getRemaining())
                )
        ).withTimeout(30000 - parkThresholdMs)
        .andThen(
                new SequentialCommandGroup(
                        new FollowCommand(robot, Paths.line(Robot.pose, point10.pose()).linear(Robot.pose, point10.pose()), parkThresholdMs).withFlowerOff()
//                        new FollowCommand(robot, Sid.path10(), parkThresholdMs)
                )
        );
    }
}
