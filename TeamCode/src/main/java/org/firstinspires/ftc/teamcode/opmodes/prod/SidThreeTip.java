package org.firstinspires.ftc.teamcode.opmodes.prod;

import static org.firstinspires.ftc.teamcode.utils.constants.AutoConstants.AutoFollowConstants.*;
import static org.firstinspires.ftc.teamcode.utils.constants.AutoConstants.SidPoses.*;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.skeletonarmy.marrow.TimerEx;
import com.skeletonarmy.marrow.prompts.Prompter;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.commands.botcommands.FollowCommand;
import org.firstinspires.ftc.teamcode.robot.commands.botcommands.IntakeForTimeCommand;
import org.firstinspires.ftc.teamcode.robot.commands.botcommands.ShootCommand;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.FlowerIntakeCommand;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.IntakeCommand;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.TurretCommand;
import org.firstinspires.ftc.teamcode.robot.subsystems.FlowerIntake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.AllianceSelection;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;

@Config
@Autonomous
public class SidThreeTip extends OpMode {

    TimerEx timer;

    Robot robot;

    AllianceSelection allianceSelection;
    Prompter prompter;

    Command auto;
    public static int shotCount = 4;

    public static double flowerBrakeAgression = 1.0;
    public static double flowerBrakePower = 0.2;

    public static long parkThresholdMs = 2000;

    @Override
    public void init() {
        MyTelem.init(telemetry);

        auto = null;
        timer = new TimerEx(30);
        robot = new Robot(hardwareMap);
        robot.follower.setPose(start.pose());

        RobotStates.shooterState = Shooter.ShooterState.AUTO;
        RobotStates.flowerIntakeState = FlowerIntake.FlowerIntakeState.OFF;

        robot.intake.setElementMode(Intake.ElementMode.DETECT);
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
        robot.flowerIntake.periodic();

        MyTelem.addData("Pose", Robot.pose);
        MyTelem.addData("Alliance", Robot.alliance);
        if (RobotStates.CRTurret) MyTelem.addData("Turret homed", robot.turret.isHomed());
        MyTelem.update();
    }

    @Override
    public void start() {
        if (auto == null) auto = buildAuto();

        auto.schedule();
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
            return Paths.line(start.pose(), point1.pose()).constant(point1.pose());
        }

        public static Path path2() {
            return Paths.curve(point1.pose(), point2Control1.pose(), point2Control2.pose(), point2.pose())
                    .heading(Interpolator.piecewise()
                            .until(0.25, Interpolator.linear(point1.pose(), point2.pose()))
                            .until(1, Interpolator.tangent))
                    .with(longPathBraking());
        }

        public static Path path3() {
            return Paths.line(point2.pose(), point3.pose()).constant(point3.pose());
        }

        public static Path path4() {
            return Paths.curve(point3.pose(), point4Control1.pose(),
                    point4Control2.pose(), point4.pose())
                    .heading(Interpolator.piecewise()
                            .until(0.25, Interpolator.constant(point3.pose()))
                            .until(0.75, Interpolator.linear(point3.pose(), point4.pose()))
                            .until(1, Interpolator.constant(point4.pose())));
        }

        public static Path path5() {
            return Paths.curve(point4.pose(), point5Control1.pose(),
                    point5Control2.pose(), point5.pose())
                    .constant(point5.pose())
                    .with(longPathBraking());
        }

        public static Path path6() {
            return Paths.curve(point5.pose(), point6Control1.pose(), point6.pose()).tangent();
        }

        public static Path path7() {
            return Paths.line(point6.pose(), point7.pose())
                    .linear(point6.pose(), point7.pose());
        }

        public static Path path8() {
            return Paths.line(point7.pose(), point8.pose())
                    .constant(point8.pose())
                    .with(longPathBraking());
        }

        public static Path path9() {
            return Paths.line(point8.pose(), point9.pose()).tangent();
        }
    }

    Command buildAuto() {
        return new SequentialCommandGroup(
                new TurretCommand(robot, Turret.TurretState.CONTINUOUS),
                new ShootCommand(robot, shotCount).afterDelay(firstShotWaitMs),
                new FollowCommand(robot, Sid.path1(), cornerTimeoutMs),
                new FollowCommand(robot, Sid.path2(), longPathTimeoutMs),
                new ParallelCommandGroup(
                        new ShootCommand(robot, shotCount),
                        new FlowerIntakeCommand(robot, FlowerIntake.FlowerIntakeState.ON)
                ),
                new FollowCommand(robot, Sid.path3(), pathTimeoutMs),
                new ShootCommand(robot, shotCount + 2),
                new FollowCommand(robot, Sid.path4(), pathTimeoutMs).withFlowerOff(),
                new ParallelCommandGroup(
                        new SequentialCommandGroup(
                                new WaitCommand(250),
                                new IntakeCommand(robot, Intake.IntakeState.OFF)
                        ),
                        new FollowCommand(robot, Sid.path5(), longPathTimeoutMs)
                ),
//                new WaitUntilCommand(robot.turret::atAngle).withTimeout(1000),
                new ShootCommand(robot, shotCount + 1),
                new FollowCommand(robot, Sid.path6(), pathTimeoutMs).withFlowerOn(),
                new IntakeForTimeCommand(robot, flowerIntakeMs),
                new FollowCommand(robot, Sid.path7(), pathTimeoutMs),
                new ShootCommand(robot, shotCount),
                new FollowCommand(robot, Sid.path8(), longPathTimeoutMs)
                        .withFlowerOff(),
                new FollowCommand(robot, Sid.path9(), pathTimeoutMs)
        ).withTimeout(30000 - parkThresholdMs)
        .andThen(
                new SequentialCommandGroup(
                        new FollowCommand(robot, Paths.line(Robot.pose, point8.pose()).linear(Robot.pose, point8.pose()), parkThresholdMs),
                        new FollowCommand(robot, Sid.path9(), parkThresholdMs)
                )
        );
    }
}
