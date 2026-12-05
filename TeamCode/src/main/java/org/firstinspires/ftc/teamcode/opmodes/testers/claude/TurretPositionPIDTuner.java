package org.firstinspires.ftc.teamcode.opmodes.testers.claude;

import com.aaravdhawan25.pidautotuner.ftc.PIDMaster;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants;

@TeleOp(name = "Turret FtcAutoTune")
public class TurretPositionPIDTuner extends LinearOpMode {
    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(FtcDashboard.getInstance().getTelemetry(), telemetry);
        PIDMaster pid = new PIDMaster(
                hardwareMap, TurretTuningConfig.MOTOR_NAME, TurretTuningConfig.REVERSED, true,
                TurretTuningConfig.POSITION_TARGET_TICKS, TurretTuningConfig.POSITION_HYSTERESIS_TICKS,
                TurretTuningConfig.RELAY_AMPLITUDE, TurretTuningConfig.CYCLES_TO_COLLECT, TurretTuningConfig.CYCLES_TO_IGNORE,
                TurretTuningConfig.RELAY_TEST_TIMEOUT_S, null, 0, TurretTuningConfig.TUNE_INTEGRAL_TERM, 0);

        // the tuner's gains are power per tick; Turret's PID error is in radians
        // ticks per radian = (180 / pi) / ticksToDeg
        double ticksPerRad = Math.toDegrees(1) / NewTurretStuffConstants.ticksToDeg;

        telemetry.addLine("press start: the turret swings back and forth about 90 deg from where it is now");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        while (opModeIsActive() && !pid.isTuningComplete()) {
            pid.tuningStep(getRuntime());
            for (String line : pid.getTelemetryLines()) telemetry.addLine(line);
            telemetry.update();
        }

        if (pid.timedOut() || !pid.isTuningSuccessful()) {
            while (opModeIsActive()) {
                for (String line : pid.getTelemetryLines()) telemetry.addLine(line);
                telemetry.addLine("no steady swing: raise RELAY_AMPLITUDE in TurretTuningConfig");
                telemetry.update();
            }
            return;
        }

        while (opModeIsActive()) {
            telemetry.addData("for NewTurretStuffConstants, multiply kP and kD by", ticksPerRad);
            for (String line : pid.getResultTelemetryLines()) telemetry.addLine(line);
            if (gamepad1.a) {
                telemetry.addLine();
                for (String line : pid.liveTestStep(getRuntime())) telemetry.addLine(line);
            } else {
                pid.stopLiveTest();
            }
            telemetry.update();
        }
    }
}
