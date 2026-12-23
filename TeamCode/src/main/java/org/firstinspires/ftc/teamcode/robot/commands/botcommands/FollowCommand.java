package org.firstinspires.ftc.teamcode.robot.commands.botcommands;

import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.BlockerCommand;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.FlowerCommand;
import org.firstinspires.ftc.teamcode.robot.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.robot.subsystems.Flower;
import org.firstinspires.ftc.teamcode.utils.constants.auto.AutoFollowConstants;
import org.firstinspires.ftc.teamcode.utils.constants.DayOfMeetBooleans;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;

public class FollowCommand extends SequentialCommandGroup {
    private final Robot robot;
    private boolean shotPath = false;

    public FollowCommand(Robot robot, Path path, long timeoutMs) {
        this.robot = robot;
        addCommands(
                new InstantCommand(() -> AutoFollowConstants.applyEndConstraints(shotPath)),
                new BlockerCommand(robot, Blocker.BlockerState.BLOCKED),
                new ConditionalCommand(
                        new InstantCommand(),
                        robot.drive.followPathCommand(path).withTimeout(timeoutMs),
                        () -> DayOfMeetBooleans.blockPathsAfterStop && RobotStates.followerStopped
                )
        );
    }

    public FollowCommand stillShot() {
        shotPath = true;
        return this;
    }

    public Command withFlowerOn() {
        return alongWith(new FlowerCommand(robot, Flower.FlowerState.ON));
    }

    public Command withFlowerOff() {
        return alongWith(new FlowerCommand(robot, Flower.FlowerState.OFF));
    }
}
