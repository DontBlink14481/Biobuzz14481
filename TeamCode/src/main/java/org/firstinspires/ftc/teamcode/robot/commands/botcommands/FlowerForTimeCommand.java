package org.firstinspires.ftc.teamcode.robot.commands.botcommands;

import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.FlowerCommand;
import org.firstinspires.ftc.teamcode.robot.subsystems.Flower;

public class FlowerForTimeCommand extends SequentialCommandGroup {
    public FlowerForTimeCommand(Robot robot, long millis) {
        super(
                new FlowerCommand(robot, Flower.FlowerState.ON),
                new WaitCommand(millis),
                new FlowerCommand(robot, Flower.FlowerState.OFF)
        );
        addRequirements(robot.flower);
    }
}
