package org.firstinspires.ftc.teamcode.opmodes.prod;

import static org.firstinspires.ftc.teamcode.opmodes.prod.SidThreeTip.parkThresholdMs;
import static org.firstinspires.ftc.teamcode.utils.constants.AutoConstants.AutoFollowConstants.*;
import static org.firstinspires.ftc.teamcode.utils.constants.AutoConstants.PartnerFirstPoses.*;
import static org.firstinspires.ftc.teamcode.utils.constants.AutoConstants.SidPoses.point8;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.skeletonarmy.marrow.TimerEx;
import com.skeletonarmy.marrow.prompts.Prompter;

import org.firstinspires.ftc.teamcode.opmodes.prod.SidThreeTip.Sid;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.commands.botcommands.FollowCommand;
import org.firstinspires.ftc.teamcode.robot.commands.botcommands.IntakeForTimeCommand;
import org.firstinspires.ftc.teamcode.robot.commands.botcommands.ShootCommand;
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
public class PartnerThreeTip extends OpMode {

    TimerEx timer;

    Robot robot;

    AllianceSelection allianceSelection;

    Prompter prompter;
    Command auto;
    public static int shotCount = 4;

    public static long tipWaitMs = 8000;

    @Override
    public void init() {
        MyTelem.init(telemetry);

        auto = null;
        timer = new TimerEx(30);
        robot = new Robot(hardwareMap);
        robot.follower.setPose(start.pose());

        RobotStates.shooterState = Shooter.ShooterState.AUTO;
        RobotStates.turretState = RobotStates.CRTurret
                ? Turret.TurretState.HOMING : Turret.TurretState.RIGHTSIDE;
        Turret.turretOffset = 0;
        RobotStates.flowerIntakeState = FlowerIntake.FlowerIntakeState.OFF;

        robot.intake.setElementMode(Intake.ElementMode.DETECT);

        prompter = new Prompter(this);
        allianceSelection = new AllianceSelection(this, prompter);
    }

    @Override
    public void init_loop() {
        allianceSelection.update();
        if (auto == null && prompter.isCompleted()) auto = buildAuto();

        robot.clearBulkCache();
        robot.updatePose();
        robot.turret.periodic();
        if (RobotStates.turretState == Turret.TurretState.HOMING && robot.turret.isHomed()) {
            RobotStates.turretState = Turret.TurretState.RIGHTSIDE;
        }
        robot.flowerIntake.periodic();

        MyTelem.addData("Pose", Robot.pose);
        MyTelem.addData("Alliance", Robot.alliance);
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

    public static class PartnerFirst {
        public static Path path1() {
            return Paths.curve(start.pose(), point1Control1.pose(), point1Control2.pose(), point1.pose())
                    .constant(point1.pose());
        }

        public static Path path2() {
            return Paths.curve(point1.pose(), point2Control1.pose(), point2Control2.pose(), point2.pose())
                    .heading(Interpolator.piecewise()
                            .until(0.1, Interpolator.constant(point1.pose()))
                            .until(0.8, Interpolator.tangent)
                            .until(0.9, (curve, progress) -> Interpolator
                                    .linear(Robot.pose.heading(), point2.pose().heading())
                                    .interpolate(curve, progress))
                            .until(1, Interpolator.constant(point2.pose())));
        }

        public static Path path3() {
            return Paths.line(point2.pose(), point3.pose()).constant(point3.pose());
        }
    }

    Command buildAuto() {
        return new SequentialCommandGroup(
                new TurretCommand(robot, Turret.TurretState.CONTINUOUS),
                new WaitCommand(tipWaitMs),
                new ShootCommand(robot, shotCount).afterDelay(firstShotWaitMs),
                new FollowCommand(robot, PartnerFirst.path1(), pathTimeoutMs).withFlowerOn(),
                new ShootCommand(robot, shotCount + 2),
                new FollowCommand(robot, PartnerFirst.path2(), longPathTimeoutMs).withFlowerOff(),
                new FollowCommand(robot, PartnerFirst.path3(), longPathTimeoutMs),
//                new WaitUntilCommand(robot.turret::atAngle).withTimeout(1000),
                new ShootCommand(robot, shotCount + 1),
                new FollowCommand(robot, Sid.path6(), pathTimeoutMs).withFlowerOn(),
                new IntakeForTimeCommand(robot, flowerIntakeMs),
                new FollowCommand(robot, Sid.path7(), pathTimeoutMs),
                new ShootCommand(robot, shotCount),
                new FollowCommand(robot, Sid.path8(), longPathTimeoutMs).withFlowerOff(),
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
