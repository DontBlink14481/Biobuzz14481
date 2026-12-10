package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS;

import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.Writes;
import org.firstinspires.ftc.teamcode.utils.constants.HardwareConstants;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Subsystem;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.calculations.ShooterCalculator;
import org.firstinspires.ftc.teamcode.robot.calculations.CalculationResult;
import org.firstinspires.ftc.teamcode.utils.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.ShooterConstants;

import java.util.Objects;
import java.util.function.BooleanSupplier;

public class Shooter implements Subsystem {

    private final DcMotorEx shooterMotors;
    private final Servo hoodServo, shiftServo;
    private BooleanSupplier nectarModeSupplier = () -> false;
    private double hoodPos = 0;

    public CalculationResult lastResult = CalculationResult.invalid(0);

    public Shooter(HardwareMap hardwareMap) {
        shooterMotors = hardwareMap.get(DcMotorEx.class, HardwareConstants.shooters);
        shooterMotors.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        shooterMotors.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        hoodServo = hardwareMap.get(Servo.class, HardwareConstants.hood);
        hoodServo.setDirection(Servo.Direction.REVERSE);
        shiftServo = hardwareMap.get(Servo.class, HardwareConstants.shift);
    }

    public void setNectarModeSupplier(BooleanSupplier nectarModeSupplier) {
        this.nectarModeSupplier = Objects.requireNonNull(nectarModeSupplier);
    }

    @Override
    public void periodic() {
        setState(RobotStates.shooterState);
//        MyTelem.addData("shooterMotor current", shooterMotors.getCurrent(AMPS));
    }

    public void setState(ShooterState state) {
        if (state == null) return;
        if (RobotStates.shooterState == ShooterState.DISABLED && state != ShooterState.DISABLED) return;
        RobotStates.shooterState = state;

        switch (state) {
            case MANUAL:
                Writes.position(hoodServo, Range.clip(hoodPos, ShooterConstants.hoodMin, ShooterConstants.hoodMax));
                break;
            case AUTO:
                aimShooter();
                break;
            case OFF:
                break;
            case DISABLED:
                ShooterConstants.targetRPM = 0;
                break;
            case RESTING:
                ShooterConstants.targetRPM = ShooterConstants.restingRPM;
                break;
        }

        //bang bang
        double power;
        if (ShooterConstants.targetRPM <= 0) {
            power = 0;
        } else if (getRPM() < ShooterConstants.targetRPM) {
            power = 1;
        } else if (getRPM() > ShooterConstants.targetRPM + ShooterConstants.brakeAboveRpm) {
            power = -ShooterConstants.brakePower;
        } else {
            double hold = ShooterConstants.kF * ShooterConstants.targetRPM / ShooterConstants.maxRPM;
            power = Range.clip(hold * RobotConstants.nominalVoltage / RobotConstants.voltage, 0, 1);
        }
        Writes.power(shooterMotors, power);
        if (state != ShooterState.DISABLED) {
            Writes.position(shiftServo, nectarModeSupplier.getAsBoolean() ? ShooterConstants.nectarPos : ShooterConstants.pollenPos);
        }
    }

    private void aimShooter() {
        if (!ShooterConstants.useCalculator) {
            setTargetRPM(ShooterConstants.fixedRPM);
            Writes.position(hoodServo, ShooterConstants.fixedHood);
            return;
        }
        //pollen 71, 71+17.8, nectar 65, 65+17.8
        lastResult = ShooterCalculator.calculate(Robot.effectivePose, Robot.getGoalPose(), nectarModeSupplier.getAsBoolean());
        if (lastResult.valid) {
            setTargetRPM(lastResult.rpm);
            setHoodAngle(lastResult.hoodAngleRad);
        }
    }

    private void setHoodAngle(double angleRad) {
        Writes.position(hoodServo, ShooterCalculator.angleToHood(angleRad));
    }

    public void setTargetRPM(double targetRPM) {
        ShooterConstants.targetRPM = Math.min(targetRPM, ShooterConstants.maxRPM);
    }

    public double getTargetRPM() {
        return ShooterConstants.targetRPM;
    }

    public double getRPM() {
        return Math.abs(shooterMotors.getVelocity()) * 60.0 / ShooterConstants.ticksPerRev;
    }

    public boolean atRPM() {
        return ShooterConstants.targetRPM > 0 && Math.abs(ShooterConstants.targetRPM - getRPM()) < ShooterConstants.rpmTolerance;
    }

    public void setHoodPos(double pos) {
        hoodPos = pos;
    }

    public double getHoodPos() {
        return hoodServo.getPosition();
    }

    public enum ShooterState {
        MANUAL, AUTO, OFF, DISABLED, RESTING
    }
}