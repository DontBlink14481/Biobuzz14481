package org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands;

import com.seattlesolvers.solverslib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.utils.MyTelem;

public class TelemCommand extends InstantCommand {
    public TelemCommand(String name, Object value){
        super(() -> MyTelem.addData(name, value));
    }
}
