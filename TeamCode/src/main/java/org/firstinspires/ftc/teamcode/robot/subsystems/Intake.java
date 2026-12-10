package org.firstinspires.ftc.teamcode.robot.subsystems;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.StallDetector;
import org.firstinspires.ftc.teamcode.utils.Writes;
import org.firstinspires.ftc.teamcode.utils.constants.HardwareConstants;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Subsystem;

import org.firstinspires.ftc.teamcode.robot.calculations.VelocityCalculator;
import org.firstinspires.ftc.teamcode.utils.constants.IntakeConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;

public class Intake implements Subsystem {

    private final DcMotorEx intakeMotor, transferMotor;

    public Servo pinchServo;
    private final DigitalChannel leftBeamBreak, rightBeamBreak;

    private ElementMode elementMode = ElementMode.DETECT;

    public boolean leftTriggered, rightTriggered;
    private boolean inNectarMode = false;
    private final ElapsedTime beamTimer = new ElapsedTime();
    private final ElapsedTime modeTimer = new ElapsedTime();

    private final StallDetector intakeStall, transferStall;
    private IntakeState lastState = null;

    public Intake(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotorEx.class, HardwareConstants.intake);
        intakeMotor.setDirection(DcMotorEx.Direction.FORWARD);
        intakeMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        intakeMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        transferMotor = hardwareMap.get(DcMotorEx.class, HardwareConstants.transfer);
        transferMotor.setDirection(DcMotorEx.Direction.REVERSE);
        transferMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        transferMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        intakeStall = new StallDetector(intakeMotor);
        transferStall = new StallDetector(transferMotor);

        pinchServo = hardwareMap.get(Servo.class, HardwareConstants.pinch);
        leftBeamBreak = hardwareMap.get(DigitalChannel.class, HardwareConstants.beambreak1);
        rightBeamBreak = hardwareMap.get(DigitalChannel.class, HardwareConstants.beambreak2);
    }

    @Override
    public void periodic() {
        updateNectarMode();
        setState(RobotStates.intakeState);

        MyTelem.addData("intake stalled", intakeStall.isStalled());
        MyTelem.addData("transfer stalled", transferStall.isStalled());
//        MyTelem.addData("transfer Motor amps", transferMotor.getCurrent(CurrentUnit.AMPS));
//        MyTelem.addData("intake Motor amps", intakeMotor.getCurrent(CurrentUnit.AMPS));
    }

    public void setState(IntakeState state) {
        if (state == null) return;
        if (RobotStates.intakeState == IntakeState.DISABLED && state != IntakeState.DISABLED) return;
        RobotStates.intakeState = state;
        if (state != IntakeState.DISABLED) {
            Writes.position(pinchServo, inNectarMode ? IntakeConstants.nectarPos : IntakeConstants.pollenPos);
        }

        if (state != lastState) clearStall();
        lastState = state;

        double intakePower, transferPower;
        switch (state) {
            case IN:
                intakePower = IntakeConstants.inPower;
                transferPower = VelocityCalculator.feedAllowed() ? IntakeConstants.transferInPower : 0;
                break;
            case OUT:
                intakePower = IntakeConstants.outPower;
                transferPower = IntakeConstants.transferOutPower;
                break;
            case HOLD:
                intakePower = IntakeConstants.inPower;
                transferPower = 0;
                break;
            case TRANSFER_ONLY:
                intakePower = 0;
                transferPower = IntakeConstants.transferInPower * RobotConstants.nominalVoltage / RobotConstants.voltage;
                break;
            default:
                intakePower = 0;
                transferPower = 0;
                break;
        }
        boolean blocked = RobotStates.blockerState == Blocker.BlockerState.BLOCKED;
        Writes.power(intakeMotor, intakeStall.update(intakePower, IntakeConstants.intakeCurrentLimit, IntakeConstants.stallMs, blocked));
        Writes.power(transferMotor, transferStall.update(transferPower, IntakeConstants.transferCurrentLimit, IntakeConstants.stallMs, blocked));
    }

    public void clearStall() {
        intakeStall.clear();
        transferStall.clear();
    }

    public boolean isIntakeStalled() {
        return intakeStall.isStalled();
    }

    public boolean isTransferStalled() {
        return transferStall.isStalled();
    }

    private void updateNectarMode() {
        boolean wasTriggered = leftTriggered;
        leftTriggered = leftBeamBreak.getState();
        rightTriggered = rightBeamBreak.getState();
        if (leftTriggered != wasTriggered) beamTimer.reset();

        boolean nectar = inNectarMode;
        if (elementMode != ElementMode.DETECT) nectar = elementMode == ElementMode.NECTAR;
        else if (leftTriggered && beamTimer.milliseconds() >= IntakeConstants.nectarConfirmMs) nectar = true;
        else if (!leftTriggered && beamTimer.milliseconds() >= IntakeConstants.nectarDelayMs) nectar = false;

        if (nectar != inNectarMode) modeTimer.reset();
        inNectarMode = nectar;
    }

    public boolean inNectarMode() {
        return inNectarMode;
    }

    public boolean servosSettled() {
        return modeTimer.milliseconds() >= IntakeConstants.servoMoveMs;
    }

    public void setElementMode(ElementMode elementMode) {
        if (elementMode != null) this.elementMode = elementMode;
    }

    public enum ElementMode {
        DETECT, POLLEN, NECTAR
    }

    public enum IntakeState {
        IN, OUT, HOLD, TRANSFER_ONLY, OFF, DISABLED
    }
}