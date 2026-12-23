package org.firstinspires.ftc.teamcode.opmodes.testers.auto;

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

import org.firstinspires.ftc.teamcode.opmodes.prod.auto.PartnerThreeTip.Partner;
import org.firstinspires.ftc.teamcode.opmodes.prod.auto.SidThreeTip.Sid;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.utils.MyTelem;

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
        return Partner.startPose();
    }

    Command buildAuto() {
        return new SequentialCommandGroup(
                follow(Partner.path1()),
                follow(Sid.path3()),
                follow(Sid.path4()),
                follow(Sid.path5()),
                follow(Sid.path6()),
                follow(Sid.path7()),
                follow(Sid.path8()),
                follow(Sid.path9()),
                follow(Sid.path10())
        );
    }
}
