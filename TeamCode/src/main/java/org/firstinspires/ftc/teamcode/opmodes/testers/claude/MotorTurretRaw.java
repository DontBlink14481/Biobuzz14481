package org.firstinspires.ftc.teamcode.opmodes.testers.claude;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.utils.constants.HardwareConstants;

// no Turret class, no PID, no Writes: stick x -> motor power
@TeleOp(name = "Motor Turret 0 Raw")
public class MotorTurretRaw extends LinearOpMode {
    public void runOpMode() {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, HardwareConstants.turret1);
        motor.setDirection(DcMotorEx.Direction.REVERSE);
        motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        DigitalChannel limitSwitch = hardwareMap.get(DigitalChannel.class, HardwareConstants.limitSwitch);
        limitSwitch.setMode(DigitalChannel.Mode.INPUT);

        telemetry.addLine("gamepad1 left stick x = power. dpad left = -0.6, dpad right = +0.6");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double power = gamepad1.left_stick_x;
            if (gamepad1.dpad_left) power = -0.6;
            if (gamepad1.dpad_right) power = 0.6;
            motor.setPower(power);

            telemetry.addData("power sent", power);
            telemetry.addData("power read", motor.getPower());
            telemetry.addData("ticks", motor.getCurrentPosition());
            telemetry.addData("amps", motor.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("switch pressed", !limitSwitch.getState());
            telemetry.update();
        }
    }
}
