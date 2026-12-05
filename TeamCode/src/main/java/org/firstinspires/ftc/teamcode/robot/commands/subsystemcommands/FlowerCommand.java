package org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands;

import com.seattlesolvers.solverslib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.subsystems.Flower;

public class FlowerCommand extends InstantCommand {
    public FlowerCommand(Robot robot, Flower.FlowerState state) {
        super(() -> robot.flower.setState(state));
        addRequirements(robot.flower);
    }
}
