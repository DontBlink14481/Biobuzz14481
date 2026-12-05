package org.firstinspires.ftc.teamcode.opmodes.testers.autos;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.opmodes.prod.PartnerThreeTip.PartnerFirst;
import org.firstinspires.ftc.teamcode.opmodes.prod.SidThreeTip.Sid;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.AutoConstants.PartnerFirstPoses;

@Autonomous
public class PartnerPathTester extends OpMode {
    Follower follower;
    Command auto;
    int pathNumber;

    Command follow(Path path) {
        return new SequentialCommandGroup(
                new InstantCommand(() -> pathNumber++),
                new FollowPathCommand(follower, path)
        );
    }

    @Override
    public void init() {
        MyTelem.init(telemetry);
        CommandScheduler.getInstance().reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startingPose());
        Robot.pose = follower.pose();
    }

    @Override
    public void start() {
        pathNumber = 0;
        auto = buildAuto();
        auto.schedule();
    }

    @Override
    public void loop() {
        follower.update();
        Robot.pose = follower.pose();
        CommandScheduler.getInstance().run();

        MyTelem.addData("Path", pathNumber);
        MyTelem.addData("Pose", Robot.pose);
        MyTelem.update();
        if (!auto.isScheduled()) requestOpModeStop();
    }

    @Override
    public void stop() {
        if (auto != null) auto.cancel();
        if (follower != null) follower.stop();
        CommandScheduler.getInstance().reset();
    }

    Pose startingPose() {
        return PartnerFirstPoses.start.pose();
    }

    Command buildAuto() {
        return new SequentialCommandGroup(
                follow(PartnerFirst.path1()),
                follow(PartnerFirst.path2()),
                follow(PartnerFirst.path3()),
                follow(Sid.path6()),
                follow(Sid.path7()),
                follow(Sid.path8()),
                follow(Sid.path9())
        );
    }
}
