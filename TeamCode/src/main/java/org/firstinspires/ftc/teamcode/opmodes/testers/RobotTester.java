package org.firstinspires.ftc.teamcode.opmodes.testers;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandGroupBase;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.FlowerIntakeCommand;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.TelemCommand;
import org.firstinspires.ftc.teamcode.robot.subsystems.FlowerIntake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;

@TeleOp(name="my coolest idea", group="optesters")
public class RobotTester extends OpMode {
    Robot robot;

    @Override
    public void init() {
        MyTelem.init(telemetry);
        robot = new Robot(hardwareMap);
        robot.follower.setPose(new Pose(58, 6.5, 90));

        RobotStates.shooterState = Shooter.ShooterState.AUTO;
        RobotStates.turretState = Turret.TurretState.HOMING;
        RobotStates.flowerIntakeState = FlowerIntake.FlowerIntakeState.OFF;

        robot.intake.setElementMode(Intake.ElementMode.DETECT);

    }

    @Override
    public void init_loop() {
        robot.updatePose();
        robot.clearBulkCache();
        robot.turret.periodic(); robot.flowerIntake.periodic();

        if(robot.turret.isHomed()){
            RobotStates.turretState = Turret.TurretState.RIGHTSIDE;
        }
    }

    @Override
    public void start() {
        CommandGroupBase test = new SequentialCommandGroup(
            new TelemCommand("Flower Intake State", "Untested"),
            new TelemCommand("Turret State", "Untested"),
            new TelemCommand("Intake & Transfer State", "Untested"),
            new TelemCommand("Blocker State", "Untested"),
            new TelemCommand("Hood State", "Untested"),
            new TelemCommand("Shift State", ""),
            new TelemCommand("RPM State", "Untested"),
            new TelemCommand("Drivetrain State", "Untested"),
            new TelemCommand("Testing State", "Not Testing"),

            new FlowerIntakeCommand(robot, FlowerIntake.FlowerIntakeState.ON),
            new WaitCommand(1000),
            new FlowerIntakeCommand(robot, FlowerIntake.FlowerIntakeState.OFF),
            new WaitCommand(1000),
                new TelemCommand("Flower Intake State", "Tested")


        );

    }

    @Override
    public void loop() {

    }

    @Override
    public void stop(){

    }
}
