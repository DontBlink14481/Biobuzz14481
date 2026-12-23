package org.firstinspires.ftc.teamcode.opmodes.prod.auto;

import static org.firstinspires.ftc.teamcode.opmodes.prod.auto.SidThreeTip.parkInPerSec;
import static org.firstinspires.ftc.teamcode.opmodes.prod.auto.SidThreeTip.parkThresholdMs;
import static org.firstinspires.ftc.teamcode.opmodes.prod.auto.SidThreeTip.shotCount;
import static org.firstinspires.ftc.teamcode.utils.constants.auto.AutoFollowConstants.*;
import static org.firstinspires.ftc.teamcode.utils.constants.auto.SidPoses.*;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.DeferredCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.skeletonarmy.marrow.TimerEx;
import com.skeletonarmy.marrow.prompts.Prompter;

import org.firstinspires.ftc.teamcode.opmodes.prod.auto.SidThreeTip.Sid;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.commands.botcommands.FollowCommand;
import org.firstinspires.ftc.teamcode.robot.commands.botcommands.IntakeForTimeCommand;
import org.firstinspires.ftc.teamcode.robot.commands.botcommands.ShootCommand;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.IntakeCommand;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.TurretCommand;
import org.firstinspires.ftc.teamcode.robot.subsystems.Flower;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.AllianceSelection;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.auto.SidPoses;
import org.firstinspires.ftc.teamcode.utils.constants.DayOfMeetBooleans;
import org.firstinspires.ftc.teamcode.utils.constants.LimelightConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;

import java.util.Arrays;

@Config
@Autonomous(preselectTeleOp = "Zero2")
public class PartnerThreeTip extends OpMode {

    TimerEx timer;

    Robot robot;

    AllianceSelection allianceSelection;
    Prompter prompter;

    Command auto;
    boolean finished;
    boolean parking;

    ElapsedTime tipTimer;
    double nextTipCheckMs;

    public static double fieldWidth = 141.5;
    public static long tipCheckMs = 2000;
    public static long tipWaitMs = 8000;

    @Override
    public void init() {
        MyTelem.init(telemetry);

        auto = null;
        finished = false;
        parking = false;
        tipTimer = new ElapsedTime();
        nextTipCheckMs = 0;
        timer = new TimerEx(30);
        robot = new Robot(hardwareMap);
        robot.setPose(Partner.startPose());

        RobotStates.shooterState = Shooter.ShooterState.AUTO;
        RobotStates.flowerState = Flower.FlowerState.OFF;

        robot.intake.setElementMode(Intake.ElementMode.POLLEN);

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
        auto.schedule();
        timer.start();
    }

    @Override
    public void loop() {
        if (!RobotStates.followerStopped && DayOfMeetBooleans.stopBeforeEnd && timer.getRemaining() * 1000 <= stopBeforeEndMs) {
            RobotStates.followerStopped = true;
            robot.drive.stop();
        }
        MyTelem.addData("Pose", Robot.pose);
        MyTelem.addData("Alliance", Robot.alliance);
        MyTelem.addData("TIME LEFT", timer.getRemaining());
        MyTelem.addData("Hive up", robot.limelight.isUp());

        robot.update();
    }

    @Override
    public void stop() {
        robot.stop();
    }

    public static class Partner {
        public static Pose startPose() {
            return new Pose(SidPoses.start.x, fieldWidth - SidPoses.start.y,
                    Math.toRadians((360 - SidPoses.start.headingDeg) % 360));
        }

        public static Path path1() {
            return Paths.line(startPose(), point2.pose()).linear(startPose(), point2.pose());
        }
    }

    boolean checkTip() {
        return !robot.limelight.exists() || !robot.limelight.isUp();
    }

    boolean pollTip() {
        if (!DayOfMeetBooleans.partnerWaitForTip) return true;
        if (tipTimer.milliseconds() < nextTipCheckMs) return false;
        nextTipCheckMs = tipTimer.milliseconds() + tipCheckMs;
        return !robot.limelight.exists() || robot.limelight.isUp();
    }

    boolean pastCutoff() {
        if (parking && DayOfMeetBooleans.noCutoffWhileParking) return false;
        return timer.getRemaining() * 1000 <= parkThresholdMs;
    }

    Command parkFromHere() {
        Pose here = Robot.pose;
        double parkMs = Math.hypot(point10.x - here.x(), point10.y - here.y()) / parkInPerSec * 1000;
        if (finished || parkMs > timer.getRemaining() * 1000 - stopBeforeEndMs) return new InstantCommand();
        return new FollowCommand(robot, Paths.line(here, point10.pose()).linear(here, point10.pose()), parkThresholdMs).withFlowerOff();
    }

    Command lookAtHive() {
        return new SequentialCommandGroup(
                new InstantCommand(robot.limelight::clear),
                new WaitUntilCommand(() -> !robot.limelight.exists() || robot.limelight.isUp()).withTimeout(LimelightConstants.checkWaitMs)
        );
    }

    Command buildAuto() {
        return new SequentialCommandGroup(
                new TurretCommand(robot, Turret.TurretState.SET),
                new FollowCommand(robot, Partner.path1(), pathTimeoutMs).stillShot().withFlowerOn(),
                new WaitUntilCommand(this::pollTip).withTimeout(tipWaitMs),
                ShootCommand.andIntake(robot, shotCount),
                new FollowCommand(robot, Sid.path3(), pathTimeoutMs).stillShot(),
                ShootCommand.andIntake(robot, shotCount + 1),
                new FollowCommand(robot, Sid.path4(), 4000).withFlowerOff(),
                new ParallelCommandGroup(
                        new SequentialCommandGroup(
                                new WaitCommand(500),
                                new IntakeCommand(robot, Intake.IntakeState.OFF)
                        ),
                        new FollowCommand(robot, Sid.path5(), longPathTimeoutMs).withFlowerOn()
                ),
                lookAtHive(),
                new ConditionalCommand(
                        new SequentialCommandGroup(
                                new FollowCommand(robot, Sid.path6(), longPathTimeoutMs).stillShot(),
                                new ShootCommand(robot, shotCount),
                                new FollowCommand(robot, Sid.path7(), pathTimeoutMs).withFlowerOn()
                        ),
                        new SequentialCommandGroup(
                                new WaitCommand(250),
                                new ShootCommand(robot, shotCount),
                                new FollowCommand(robot, Sid.alternatePath6And7(), longPathTimeoutMs).withFlowerOn()
                        ),
                        this::checkTip
                ),
                new IntakeForTimeCommand(robot, flowerIntakeMs),
                new FollowCommand(robot, Sid.path8(), longPathTimeoutMs).stillShot(),
                lookAtHive(),
                new ConditionalCommand(
                        new SequentialCommandGroup(
                                new ShootCommand(robot, shotCount),
                                new FollowCommand(robot, Sid.park(), longPathTimeoutMs).withFlowerOff().beforeStarting(() -> parking = true)
                        ),
                        new DeferredCommand(this::parkFromHere, Arrays.asList(robot.drive, robot.blocker, robot.flower)).beforeStarting(() -> parking = true),
                        () -> !checkTip()
                ),
                new InstantCommand(() -> finished = true)
        ).interruptOn(this::pastCutoff)
        .andThen(new DeferredCommand(this::parkFromHere, Arrays.asList(robot.drive, robot.blocker, robot.flower)));
    }
}
