package org.firstinspires.ftc.teamcode.opmodes.testers;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.Writes;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.ShooterConstants;

@Config
@TeleOp(name = "ShooterTester")
public class ShooterTester extends LinearOpMode {
    public static double rpm = 0;
    public static double hoodPosition = ShooterConstants.hoodMin;
    public static boolean nectarMode = false;

    @Override
    public void runOpMode() {
        MyTelem.init(telemetry);
        Writes.clear();
        Shooter shooter = new Shooter(hardwareMap);
        shooter.setNectarModeSupplier(() -> nectarMode);

        waitForStart();
        if (isStopRequested()) return;

        Shooter.ShooterState previousState = RobotStates.shooterState;
        RobotStates.shooterState = Shooter.ShooterState.MANUAL;

        while (opModeIsActive()) {
            shooter.setNectarModeSupplier(() -> nectarMode);
            shooter.setHoodPos(hoodPosition);
            shooter.setTargetRPM(Math.max(0, rpm));
            shooter.periodic();

            MyTelem.addData("Mode", nectarMode ? "Nectar" : "Pollen");
            MyTelem.addData("Target RPM", shooter.getTargetRPM());
            MyTelem.addData("Measured RPM", shooter.getRPM());
            MyTelem.addData("At RPM", shooter.atRPM());
            if (nectarMode) {
                MyTelem.addData("Requested hood position", hoodPosition);
                MyTelem.addData("Hood servo position", shooter.getHoodPos());
            } else {
                MyTelem.addData("Fixed pollen angle (deg)", ShooterConstants.pollenAngle);
            }
            MyTelem.update();
            idle();
        }

        shooter.setState(Shooter.ShooterState.DISABLED);
        RobotStates.shooterState = previousState;
    }
}
