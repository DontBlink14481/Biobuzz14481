package org.firstinspires.ftc.teamcode.robot.commands.botcommands;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.calculations.VelocityCalculator;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.BlockerCommand;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.IntakeCommand;
import org.firstinspires.ftc.teamcode.robot.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.utils.constants.IntakeConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.ShooterConstants;

public class ShootCommand extends SequentialCommandGroup {

    private final Robot robot;
    private double fedMs;

    public ShootCommand(Robot robot) {
        this(robot, Integer.MAX_VALUE);
    }

    public ShootCommand(Robot robot, int count) {
        this.robot = robot;

//        SequentialCommandGroup switches = new SequentialCommandGroup();
////        for (int i = 0; i < 8; i++) {
////            switches.addCommands(
////                    new WaitUntilCommand(() -> !robot.intake.servosSettled()),
////                    new IntakeCommand(robot, Intake.IntakeState.HOLD),
////                    new WaitUntilCommand(this::ready).withTimeout(Math.round(IntakeConstants.holdMaxMs)),
//                    new IntakeCommand(robot, Intake.IntakeState.IN)
////            );
//        }

        addCommands(
                new BlockerCommand(robot, Blocker.BlockerState.BLOCKED),
                new InstantCommand(() -> IntakeConstants.inPower = 1),
                new InstantCommand(() -> IntakeConstants.transferInPower = 1),
                new InstantCommand(() -> robot.intake.intakeOverCurrent = false),
                new InstantCommand(() -> robot.intake.intakeOverCurrent = false),
                new ParallelRaceGroup(
                    new WaitUntilCommand(this::ready),
                    new WaitCommand((Math.round(ShooterConstants.spinUpTimeout)))
                ),
                new InstantCommand(() -> fedMs = 0),
                new BlockerCommand(robot, Blocker.BlockerState.UNBLOCKED),
                new IntakeCommand(robot, Intake.IntakeState.IN),
                new WaitUntilCommand(() -> (fedMs += RobotStates.intakeState == Intake.IntakeState.IN && VelocityCalculator.feedAllowed() ? Robot.loopMs : 0)
                        >= count * IntakeConstants.feedPerPiece)
        );
        addRequirements(robot.intake, robot.blocker);
    }

    public Command afterDelay(long waitMs) {
        return new SequentialCommandGroup(
                new WaitCommand(waitMs),
                this
        );
    }

    private boolean ready() {
        return robot.intake.servosSettled() && robot.shooter.atRPM();
    }

    @Override
    public void end(boolean interrupted) {
        super.end(interrupted);
        robot.blocker.setState(Blocker.BlockerState.BLOCKED);
        if (RobotStates.intakeState == Intake.IntakeState.HOLD) robot.intake.setState(Intake.IntakeState.IN);
    }
}
