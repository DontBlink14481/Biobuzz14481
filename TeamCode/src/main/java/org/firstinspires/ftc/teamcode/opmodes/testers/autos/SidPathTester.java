package org.firstinspires.ftc.teamcode.opmodes.testers.autos;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.skeletonarmy.marrow.prompts.Prompter;
import com.skeletonarmy.marrow.prompts.ValuePrompt;

import org.firstinspires.ftc.teamcode.opmodes.prod.SidThreeTip.Sid;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.AutoConstants.SidPoses;

@Config
@Autonomous
public class SidPathTester extends OpMode {
    public static boolean useOriginalRoute = true;

    Follower follower;
    Prompter prompter;
    boolean runOriginalRoute;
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
        prompter = new Prompter(this);
        prompter.prompt("route", new ValuePrompt<>("Route (0 = Alternate, 1 = Original)",
                Integer.class, 0, 1, useOriginalRoute ? 1 : 0, 1));
        prompter.onComplete(() -> useOriginalRoute = prompter.<Integer>get("route") == 1);
    }

    @Override
    public void init_loop() {
        if (prompter.isCompleted()) {
            telemetry.addData("Route", useOriginalRoute ? "Original" : "Alternate");
        }
        prompter.run();
    }

    @Override
    public void start() {
        pathNumber = 0;
        runOriginalRoute = useOriginalRoute;
        auto = buildAuto();
        auto.schedule();
    }

    @Override
    public void loop() {
        follower.update();
        Robot.pose = follower.pose();
        CommandScheduler.getInstance().run();

        MyTelem.addData("Route", runOriginalRoute ? "Original" : "Alternate");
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
        return SidPoses.start.pose();
    }

    Command buildAuto() {
        return new SequentialCommandGroup(
                follow(Sid.path1()),
                follow(Sid.path2()),
//                follow(Sid.path3()),
                follow(Sid.path4()),
                follow(Sid.path5()),
                new ConditionalCommand(
                        new SequentialCommandGroup(follow(Sid.path6()), follow(Sid.path7())),
                        new SequentialCommandGroup(
                                follow(Sid.alternatePath6And7()),
                                new InstantCommand(() -> pathNumber++)
                        ),
                        () -> runOriginalRoute
                ),
                follow(Sid.path8()),
                follow(Sid.path9()),
                follow(Sid.path10())
        );
    }
}
