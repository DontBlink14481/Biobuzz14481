package org.firstinspires.ftc.teamcode.opmodes.testers;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandGroupBase;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.FlowerCommand;
import org.firstinspires.ftc.teamcode.robot.commands.subsystemcommands.TelemCommand;
import org.firstinspires.ftc.teamcode.robot.subsystems.Flower;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.RobotConstants;

@TeleOp(name="my coolest idea", group="optesters")
public class RobotTester extends OpMode {
    Robot robot;

    @Override
    public void init() {
        MyTelem.init(telemetry);
        robot = new Robot(hardwareMap);
        robot.follower.setPose(RobotConstants.startPose.pose());

        RobotStates.shooterState = Shooter.ShooterState.AUTO;
        RobotStates.turretState = Turret.TurretState.HOMING;
        RobotStates.flowerState = Flower.FlowerState.OFF;

        robot.intake.setElementMode(Intake.ElementMode.DETECT);

    }

    @Override
    public void init_loop() {
        robot.updatePose();
        robot.clearBulkCache();
        robot.turret.periodic(); robot.flower.periodic();

        if(robot.turret.isHomed()){
            RobotStates.turretState = Turret.TurretState.RIGHTSIDE;
        }
    }

    @Override
    public void start() {
        CommandGroupBase test = new SequentialCommandGroup(
            new TelemCommand("Flower State", "Untested"),
            new TelemCommand("Turret State", "Untested"),
            new TelemCommand("Intake & Transfer State", "Untested"),
            new TelemCommand("Blocker State", "Untested"),
            new TelemCommand("Hood State", "Untested"),
            new TelemCommand("Shift State", ""),
            new TelemCommand("RPM State", "Untested"),
            new TelemCommand("Drivetrain State", "Untested"),
            new TelemCommand("Testing State", "Not Testing"),

            new FlowerCommand(robot, Flower.FlowerState.ON),
            new WaitCommand(1000),
            new FlowerCommand(robot, Flower.FlowerState.OFF),
            new WaitCommand(1000),
                new TelemCommand("Flower State", "Tested")


        );

    }

    @Override
    public void loop() {

    }

    @Override
    public void stop(){

    }
}
