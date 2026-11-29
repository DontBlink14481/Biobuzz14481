package org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands;

import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants;

public class TurretCommandReset extends SequentialCommandGroup {
    public TurretCommandReset(Robot robot) {
        super(
                new TurretCommand(robot, Turret.TurretState.HOMING),
                new WaitUntilCommand(robot.turret::limitPressed).withTimeout(Math.round(NewTurretStuffConstants.homeTimeoutMs)),
                new TurretCommand(robot, Turret.TurretState.CONTINUOUS)
        );
    }
}
