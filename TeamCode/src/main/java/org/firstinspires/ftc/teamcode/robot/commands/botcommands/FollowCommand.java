package org.firstinspires.ftc.teamcode.robot.commands.botcommands;

import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.BlockerCommand;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.FlowerCommand;
import org.firstinspires.ftc.teamcode.robot.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.robot.subsystems.Flower;

public class FollowCommand extends SequentialCommandGroup {
    private final Robot robot;

    public FollowCommand(Robot robot, Path path, long timeoutMs) {
        super(
                new BlockerCommand(robot, Blocker.BlockerState.BLOCKED),
                new FollowPathCommand(robot.follower, path).withTimeout(timeoutMs)
        );
        this.robot = robot;
    }

    public Command withFlowerOn() {
        return alongWith(new FlowerCommand(robot, Flower.FlowerState.ON));
    }

    public Command withFlowerOff() {
        return alongWith(new FlowerCommand(robot, Flower.FlowerState.OFF));
    }
}
