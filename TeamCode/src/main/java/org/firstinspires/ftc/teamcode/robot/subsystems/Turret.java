package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.firstinspires.ftc.teamcode.utils.constants.TurretConstants.degreesPerTurretTooth;
import static org.firstinspires.ftc.teamcode.utils.constants.TurretConstants.targetAngleTesting;
import static org.firstinspires.ftc.teamcode.utils.constants.TurretConstants.ticksI;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.ticksToDeg;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.utils.MyTelem;
import org.firstinspires.ftc.teamcode.utils.Writes;
import org.firstinspires.ftc.teamcode.utils.constants.HardwareConstants;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.util.MathUtils;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Subsystem;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.calculations.TurretController;
import org.firstinspires.ftc.teamcode.robot.calculations.VelocityCalculator;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.utils.constants.TurretConstants;


public class Turret implements Subsystem {

    public DcMotorEx turretMotor;
    public DcMotorEx quadEncoder;
    public DigitalChannel limitSwitch;
    private final TurretController aim = new TurretController();
    private DcMotorEx.ZeroPowerBehavior zeroPower = null;
    private long lastSpeedNanos = 0;
    private int lastSpeedTicks = 0;
    private double measuredSpeed = 0, loopSec = 0.02;
    private final ElapsedTime tuneTimer = new ElapsedTime();

    public static Pose pose = new Pose(0, 0, 0);
    private boolean posePrepared;
    public static double turretOffset = 0;
    private static boolean homed = false;
    private TurretState lastCRState = null;
    private final ElapsedTime homingTimer = new ElapsedTime();

    public static double degreesThreshold = 2;
    public double targetAngleRad = 0;
    private double manualPosition = 0.5;
    private long aimUpdateCount = 0;

    public Turret(HardwareMap hardwareMap) {
        if(RobotStates.CRTurret) {
            turretMotor = hardwareMap.get(DcMotorEx.class, HardwareConstants.turret1);
            turretMotor.setDirection(DcMotorEx.Direction.REVERSE);
            turretMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            setZeroPower(DcMotorEx.ZeroPowerBehavior.FLOAT);

            quadEncoder = hardwareMap.get(DcMotorEx.class, HardwareConstants.quadEncoder);
            limitSwitch = hardwareMap.get(DigitalChannel.class, HardwareConstants.limitSwitch);
            limitSwitch.setMode(DigitalChannel.Mode.INPUT);
        }

//        turretEncoder2 = hardwareMap.get(AnalogInput.class, HardwareConstants.turretEncoder2);
    }

    public void preparePose() {
        updatePhysicalPose();
        posePrepared = true;
    }

    private void updatePhysicalPose() {
        Pose robotPose = Robot.pose;
        double heading = robotPose.heading();
        double rearOffset = TurretConstants.distFromCenter;
        pose = new Pose(
                robotPose.x() - rearOffset * Math.cos(heading),
                robotPose.y() - rearOffset * Math.sin(heading),
                heading + getAngle());
    }

    @Override
    public void periodic() {
        if (!posePrepared) {
            updatePhysicalPose();
            Robot.effectivePose = new Pose(pose.x(), pose.y(), Robot.pose.heading());
            VelocityCalculator.turretRate = 0;
        }
        posePrepared = false;

        measureSpeed();
        MyTelem.addData("turret motor amps", turretMotor.getCurrent(CurrentUnit.AMPS));
        setCRState(RobotStates.turretState);
        MyTelem.addData("turret holding", aim.isHolding());
        MyTelem.addData("turret error deg", Math.toDegrees(aim.lastError));
        MyTelem.addData("turret speed deg/s", Math.toDegrees(measuredSpeed));
        MyTelem.addData("turret planned speed deg/s", Math.toDegrees(aim.lastPlannedSpeed));
        MyTelem.addData("turret target speed deg/s", Math.toDegrees(aim.lastTargetRate));
        MyTelem.addData("turret power cmd", aim.lastPower);
    }

    private void measureSpeed() {
        long now = System.nanoTime();
        int ticks = getTicks();
        if (lastSpeedNanos != 0) {
            loopSec = Math.max((now - lastSpeedNanos) / 1e9, 1e-3);
            measuredSpeed = Math.toRadians(NewTurretStuffConstants.encoderSign * (ticks - lastSpeedTicks) * ticksToDeg) / loopSec;
        }
        lastSpeedNanos = now;
        lastSpeedTicks = ticks;
    }

//    public void setState(TurretState state) {
//        if (state == null) return;
//        if (RobotStates.turretState == TurretState.DISABLED && state != TurretState.DISABLED) return;
//        RobotStates.turretState = state;
//        calculateTurret();
//
//        if (RobotStates.CRTurret) {
//            setCRState(state);
//            return;
//        }
//
//        switch (state) {
//            case MANUAL:
//                setPosition(manualPosition);
//                break;
//            case CONTINUOUS: case SET:
//                setAngle(targetAngleRad + Math.toRadians(turretOffset * degreesPerTurretTooth));
//                break;
//            case TUNING:
//                setAngle(Math.toRadians(targetAngleTesting));
//                break;
//            case CENTER:
//                setPosition(TurretConstants.forwardPos);
//                break;
//            case RIGHTSIDECR: case RIGHTSIDE:
//                setAngle(Math.toRadians(-90));
//                break;
//            case DISABLED:
//                setPosition(0.5);
//                break;
//            default:
//                break;
//        }
//    }

    private void setCRState(TurretState state) {
        if (state == null) return;
        if (RobotStates.turretState == TurretState.DISABLED && state != TurretState.DISABLED) return;
        RobotStates.turretState = state;
        calculateTurret();
        switch (state) {
            case CONTINUOUS:
            case SET:
                setAngle(targetAngleRad + Math.toRadians(turretOffset * degreesPerTurretTooth), VelocityCalculator.turretRate);
                break;
            case TUNING: {
                if (lastCRState != TurretState.TUNING) tuneTimer.reset();
                double sweep = Math.toRadians(TurretConstants.tuneSweepDeg);
                double w = 2 * Math.PI / Math.max(TurretConstants.tuneSweepPeriodSec, 0.5);
                double t = tuneTimer.seconds();
                setAngle(Math.toRadians(targetAngleTesting) + sweep * Math.sin(w * t), sweep * w * Math.cos(w * t));
                break;
            }
            case CENTER:
                setAngle(0);
                break;
            case RIGHTSIDECR: case RIGHTSIDE:
                setAngle(Math.toRadians(-90));
                break;
            case HOMING:
                if (lastCRState != TurretState.HOMING) {
                    homingTimer.reset();
                    homed = false;
                }
                if (!homed && limitPressed()) {
                    ticksI = getTicks();
                    homed = true;
                }
                aim.reset();
                setZeroPower(DcMotorEx.ZeroPowerBehavior.FLOAT);
                setPower(!homed && homingTimer.milliseconds() < NewTurretStuffConstants.homeTimeoutMs ? NewTurretStuffConstants.homePower : 0);
                break;
            default:
                aim.reset();
                setZeroPower(DcMotorEx.ZeroPowerBehavior.FLOAT);
                setPower(0);
                break;
        }
        lastCRState = state;
    }

    public boolean limitPressed() {
        return limitSwitch != null && !limitSwitch.getState();
    }

    public boolean isHomed() {
        return homed;
    }

    public void zeroForward() {
        ticksI = getTicks() + NewTurretStuffConstants.switchDeg / (NewTurretStuffConstants.encoderSign * ticksToDeg);
        homed = true;
    }

    public double getSpeed() {
        return measuredSpeed;
    }

    public int getTicks() {
        return quadEncoder == null ? 0 : quadEncoder.getCurrentPosition();
    }

    private void calculateTurret() {
        Pose aim = Robot.getAimPose();
        Pose effectivePose = Robot.effectivePose;
        double targetFieldHeading = Math.atan2(aim.y() - effectivePose.y(), aim.x() - effectivePose.x());
        targetAngleRad = MathUtils.normalizeRadians(targetFieldHeading - effectivePose.heading(), false);
        aimUpdateCount++;
    }

    private void setAngle(double radians) {
        setAngle(radians, 0);
    }

    // rate = how fast the target is moving (rad/s), from VelocityCalculator while tracking the goal
    private void setAngle(double radians, double rate) {
        if (!homed) {
            aim.reset();
            setZeroPower(DcMotorEx.ZeroPowerBehavior.FLOAT);
            setPower(0);
            return;
        }
        setZeroPower(DcMotorEx.ZeroPowerBehavior.BRAKE);
        double error = MathUtils.normalizeRadians(radians - getAngle(), false);
        setPower(aim.update(error, measuredSpeed, rate, loopSec));
    }

    private void setZeroPower(DcMotorEx.ZeroPowerBehavior behavior) {
        if (turretMotor == null || behavior == zeroPower) return;
        turretMotor.setZeroPowerBehavior(behavior);
        zeroPower = behavior;
    }

    public boolean atAngle() {
        return Math.abs(getAngle(AngleUnit.DEGREES) - Math.toDegrees(targetAngleRad)) < degreesThreshold;
    }

    public void setPower(double power) {
        if (turretMotor == null) return;
        power *= RobotConstants.nominalVoltage / Math.max(RobotConstants.voltage, 9);
        power = Range.clip(power, -NewTurretStuffConstants.crMaxPower, NewTurretStuffConstants.crMaxPower);
        Writes.power(turretMotor, power);
    }

//    private void setPosition(double position) {
//        double clippedPosition = Range.clip(position, 0, 1);
//        if (Math.abs(clippedPosition - lastPosition) < 0.001) return;
//        lastPosition = clippedPosition;
//        turretServo1.setPosition(clippedPosition);
//        turretServo2.setPosition(clippedPosition);
//        turretServo3.setPosition(clippedPosition);
//    }

    public void setManualPosition(double position) {
        manualPosition = Range.clip(position, 0, 1);
    }

    public double getTargetAngle() {
        return targetAngleRad;
    }

    public long getAimUpdateCount() {
        return aimUpdateCount;
    }

    public double getPower() { //using as getPower for now
        return turretMotor.getPower();
//        return turretServo1 == null ? Double.NaN : turretServo1.getPosition();
    }

//    public double getServo2Position() {
//        return turretServo2 == null ? Double.NaN : turretServo2.getPosition();
//    }
//
//    public double getServo3Position() {
//        return turretServo3 == null ? Double.NaN : turretServo3.getPosition();
//    }


    public double getAngle() {
        if (RobotStates.CRTurret){
            if (turretMotor == null) return Double.NaN;
            double deg = NewTurretStuffConstants.switchDeg
                    + NewTurretStuffConstants.encoderSign * (getTicks() - ticksI) * ticksToDeg;
            return MathUtils.normalizeRadians(Math.toRadians(deg), false);
        } else {
//            if (turretEncoder2 == null) return Double.NaN;
//            double encoderRadians = MathUtils.normalizeRadians((TurretConstants.encoderZeroVoltage - getEncoderVoltage()) / turretEncoder2.getMaxVoltage() * 2 * Math.PI, false);
//            return MathUtils.normalizeRadians(encoderRadians * TurretConstants.turretRadiansPerServoRadian(), false);
        }
        return 0;
    }

    public double getAngle(AngleUnit unit) {
        return unit.fromRadians(getAngle());
    }

    public enum TurretState {
        MANUAL, CONTINUOUS, SET, CENTER, OFF, DISABLED, TUNING, RIGHTSIDECR, RIGHTSIDE, OPEN, HOMING
    }

    public void debugTurret(){
        MyTelem.addData("turret target angle", Math.toDegrees(targetAngleRad));
        MyTelem.addData("turret current angle", getAngle(AngleUnit.DEGREES));
    }
}