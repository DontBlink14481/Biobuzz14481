package org.firstinspires.ftc.teamcode.opmodes.prod;

import static org.firstinspires.ftc.teamcode.utils.constants.AutoConstants.AutoFollowConstants.*;
import static org.firstinspires.ftc.teamcode.utils.constants.AutoConstants.PartnerFirstPoses.*;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.seattlesolvers.solverslib.command.CommandGroupBase;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.skeletonarmy.marrow.TimerEx;

import org.firstinspires.ftc.teamcode.opmodes.prod.SidThreeTip.Sid;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.commands.botcommands.FollowCommand;
import org.firstinspires.ftc.teamcode.robot.commands.botcommands.IntakeForTimeCommand;
import org.firstinspires.ftc.teamcode.robot.commands.botcommands.ShootCommand;
import org.firstinspires.ftc.teamcode.robot.subsystems.FlowerIntake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.AllianceSelection;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.AutoConstants.SidPoses;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;

@Config
@Autonomous
public class PThreeTip extends OpMode {

    TimerEx timer;

    Robot robot;

    AllianceSelection allianceSelection;

    CommandGroupBase auto;
    public static int shotCount = 4;

    @Override
    public void init() {
        MyTelem.init(telemetry);

        timer = new TimerEx(30);
        robot = new Robot(hardwareMap);
        robot.follower.setPose(start.pose());

        RobotStates.shooterState = Shooter.ShooterState.AUTO;
        RobotStates.turretState = Turret.TurretState.SET;
        Turret.turretOffset = 0;
        RobotStates.flowerIntakeState = FlowerIntake.FlowerIntakeState.OFF;

        robot.intake.setElementMode(Intake.ElementMode.DETECT);

        allianceSelection = new AllianceSelection(this);
    }

    @Override
    public void init_loop() {
        allianceSelection.update();

        robot.updatePose();
        robot.turret.periodic();
        robot.flowerIntake.periodic();

        MyTelem.addData("Pose", Robot.pose);
        MyTelem.addData("Alliance", Robot.alliance);
        MyTelem.update();
    }

    @Override
    public void start() {
        auto = buildAuto();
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
        public static Path toFlower() {
            return Paths.line(start.pose(), SidPoses.routePose(SidPoses.point2)).heading(Interpolator.linear(start.pose(), SidPoses.routePose(SidPoses.point2)));
        }

        public static Path path6() {
            return Paths.curve(SidPoses.routePose(SidPoses.point4), path6Control.pose(), SidPoses.routePose(SidPoses.point6)).constant(SidPoses.routePose(SidPoses.point6)).with(longPathBraking());
        }
    }

    CommandGroupBase buildAuto() {
        return new SequentialCommandGroup(
                new FollowCommand(robot, PartnerFirst.toFlower(), pathTimeoutMs).withFlowerOn(),
                new WaitCommand(5000),
                new ShootCommand(robot, shotCount),
                new FollowCommand(robot, Sid.path3(), pathTimeoutMs)
                        .alongWith(new ShootCommand(robot, shotCount + 2)),
                new FollowCommand(robot, Sid.path4(), pathTimeoutMs).withFlowerOff(),
                new FollowCommand(robot, PartnerFirst.path6(), longPathTimeoutMs).withFlowerOn(),
                new ShootCommand(robot, shotCount),
                new FollowCommand(robot, Sid.path7(), longPathTimeoutMs),
                new IntakeForTimeCommand(robot, flowerIntakeMs),
                new FollowCommand(robot, Sid.path8(), longPathTimeoutMs),
                new ShootCommand(robot, shotCount),
                new FollowCommand(robot, Sid.path9(), longPathTimeoutMs).withFlowerOff()
        );
    }
}
