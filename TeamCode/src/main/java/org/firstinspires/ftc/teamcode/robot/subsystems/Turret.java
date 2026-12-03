package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.firstinspires.ftc.teamcode.utils.constants.TurretConstants.degreesPerTurretTooth;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.kD;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.kI;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.kP;
import static org.firstinspires.ftc.teamcode.utils.constants.TurretConstants.targetAngleTesting;
import static org.firstinspires.ftc.teamcode.utils.constants.TurretConstants.ticksI;
import static org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants.ticksToDeg;

import org.firstinspires.ftc.teamcode.utils.constants.HardwareConstants;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.seattlesolvers.solverslib.controller.PIDController;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.util.MathUtils;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Subsystem;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.NewTurretStuffConstants;
import org.firstinspires.ftc.teamcode.utils.constants.TurretConstants;

public class Turret implements Subsystem {

    private final Servo turretServo1, turretServo2, turretServo3;
    private final CRServo crTurretServo1, crTurretServo2, crTurretServo3;
    private final DcMotorEx quadEncoder;
    private final DigitalChannel limitSwitch;
    private final AnalogInput turretEncoder2;
    private PIDController crPID = new PIDController(kP, kI, kD);

    public static Pose pose = new Pose(0, 0, 0);
    public static double turretOffset = 0;
    private static boolean homed = false;
    private TurretState lastCRState = null;
    private final ElapsedTime homingTimer = new ElapsedTime();

    public static double degreesThreshold = 10;

    public double targetAngleRad = 0;
    private double manualPosition = 0.5;
    private double lastPosition = Double.NaN, lastPower = Double.NaN;
    private long aimUpdateCount = 0;

    public Turret(HardwareMap hardwareMap) {
        if(RobotStates.CRTurret) {
            crTurretServo1 = hardwareMap.get(CRServo.class, HardwareConstants.turret1);
            crTurretServo1.setDirection(CRServo.Direction.REVERSE);

            crTurretServo2 = hardwareMap.get(CRServo.class, HardwareConstants.turret2);
            crTurretServo2.setDirection(CRServo.Direction.REVERSE);

            crTurretServo3 = hardwareMap.get(CRServo.class, HardwareConstants.turret3);
            crTurretServo3.setDirection(CRServo.Direction.FORWARD);
            turretServo1 = null; turretServo2 = null; turretServo3 = null;

            quadEncoder = hardwareMap.get(DcMotorEx.class, HardwareConstants.quadEncoder);
            limitSwitch = hardwareMap.get(DigitalChannel.class, HardwareConstants.limitSwitch);
            limitSwitch.setMode(DigitalChannel.Mode.INPUT);
        }
        else {
            turretServo1 = hardwareMap.get(Servo.class, HardwareConstants.turret1);
            turretServo1.setDirection(Servo.Direction.REVERSE);

            turretServo2 = hardwareMap.get(Servo.class, HardwareConstants.turret2);
            turretServo2.setDirection(Servo.Direction.REVERSE);

            turretServo3 = hardwareMap.get(Servo.class, HardwareConstants.turret3);
            turretServo3.setDirection(Servo.Direction.FORWARD);
            crTurretServo1 = null; crTurretServo2 = null; crTurretServo3 = null;
            quadEncoder = null;
            limitSwitch = null;
        }

        crPID.setPID(kP, kI, kD);
        turretEncoder2 = hardwareMap.get(AnalogInput.class, HardwareConstants.turretEncoder2);
    }

    @Override
    public void periodic() {
        Pose robotPose = Robot.pose;
        double heading = robotPose.heading();
        pose = new Pose(
                robotPose.x() - TurretConstants.distFromCenter * Math.cos(heading),
                robotPose.y() - TurretConstants.distFromCenter * Math.sin(heading),
                heading + getAngle()
        );

        crPID.setPID(kP, kI, kD);
        setState(RobotStates.turretState);
    }

    public void setState(TurretState state) {
        if (state == null) return;
        if (RobotStates.turretState == TurretState.DISABLED && state != TurretState.DISABLED) return;
        RobotStates.turretState = state;
        calculateTurret();

        if (RobotStates.CRTurret) {
            setCRState(state);
            return;
        }

        switch (state) {
            case MANUAL:
                setPosition(manualPosition);
                break;
            case CONTINUOUS:
            case SET:
                setAngle(targetAngleRad + Math.toRadians(turretOffset * degreesPerTurretTooth));
                break;
            case TUNING:
                setAngle(Math.toRadians(targetAngleTesting));
                break;
            case CENTER:
                setPosition(TurretConstants.forwardPos);
                break;
            case RIGHTSIDECR:
            case RIGHTSIDE:
                setAngle(Math.toRadians(-90));
                break;
            case DISABLED:
                setPosition(0.5);
                break;
            default:
                break;
        }
    }

    private void setCRState(TurretState state) {
        switch (state) {
            case CONTINUOUS:
            case SET:
                setAngle(targetAngleRad + Math.toRadians(turretOffset * degreesPerTurretTooth));
                break;
            case TUNING:
                setAngle(Math.toRadians(targetAngleTesting));
                break;
            case CENTER:
                setAngle(0);
                break;
            case RIGHTSIDECR:
            case RIGHTSIDE:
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
                setPower(!homed && homingTimer.milliseconds() < NewTurretStuffConstants.homeTimeoutMs ? NewTurretStuffConstants.homePower : 0);
                break;
            default:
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

    public int getTicks() {
        return quadEncoder == null ? 0 : quadEncoder.getCurrentPosition();
    }

    private void calculateTurret() {
        Pose aim = Robot.getAimPose();
        double targetFieldHeading = Math.atan2(aim.y() - pose.y(), aim.x() - pose.x());
        targetAngleRad = MathUtils.normalizeRadians(targetFieldHeading - Robot.pose.heading(), false);
        aimUpdateCount++;
    }

    private void setAngle(double radians) {
        if (RobotStates.CRTurret) {
            if (!homed) {
                setPower(0);
                return;
            }
            // error = target - angle, wrapped to +-180
            double error = MathUtils.normalizeRadians(radians - getAngle(), false);
            // power = PID + kF * sign(error) outside 1 deg, kF per direction (and per angle if kFByAngle)
            double kF = (error > 0) ? NewTurretStuffConstants.kFLeft : NewTurretStuffConstants.kFRight;
            double friction = Math.abs(error) > Math.toRadians(1) ? kF * Math.signum(error) : 0;
            setPower(crPID.calculate(0, error) + friction);
            return;
        }

        setPosition(TurretConstants.forwardPos + Math.toDegrees(radians) * TurretConstants.posPerDeg);
    }

    public boolean atAngle() {
        return Math.abs(getAngle(AngleUnit.DEGREES) - Math.toDegrees(targetAngleRad)) < degreesThreshold;
    }

    // kF at the current angle, linear between the kFAngleDeg points
//    private double kF(boolean left) {
//        if (!NewTurretStuffConstants.kFByAngle) return left ? NewTurretStuffConstants.kFLeft : NewTurretStuffConstants.kFRight;
//        double[] angles = NewTurretStuffConstants.kFAngleDeg;
//        double[] kF = left ? NewTurretStuffConstants.kFLeftByAngle : NewTurretStuffConstants.kFRightByAngle;
//        double deg = Math.toDegrees(getAngle());
//        if (deg <= angles[0]) return kF[0];
//        for (int i = 1; i < angles.length; i++) {
//            if (deg <= angles[i]) return kF[i - 1] + (deg - angles[i - 1]) / (angles[i] - angles[i - 1]) * (kF[i] - kF[i - 1]);
//        }
//        return kF[kF.length - 1];
//    }

    public void setPower(double power) {
        if (crTurretServo1 == null) return;
        power = Range.clip(power, -NewTurretStuffConstants.crMaxPower, NewTurretStuffConstants.crMaxPower);
        if (Math.abs(power - lastPower) < 0.01 && (power != 0 || lastPower == 0)) return;
        lastPower = power;
        crTurretServo1.setPower(power);
        crTurretServo2.setPower(power);
        crTurretServo3.setPower(power);
    }

    private void setPosition(double position) {
        double clippedPosition = Range.clip(position, 0, 1);
        if (Math.abs(clippedPosition - lastPosition) < 0.001) return;
        lastPosition = clippedPosition;
        turretServo1.setPosition(clippedPosition);
        turretServo2.setPosition(clippedPosition);
        turretServo3.setPosition(clippedPosition);
    }

    public void setManualPosition(double position) {
        manualPosition = Range.clip(position, 0, 1);
    }

    public double getTargetAngle() {
        return targetAngleRad;
    }

    public long getAimUpdateCount() {
        return aimUpdateCount;
    }

    public double getPosition() {
        return turretServo1 == null ? Double.NaN : turretServo1.getPosition();
    }

    public double getServo2Position() {
        return turretServo2 == null ? Double.NaN : turretServo2.getPosition();
    }

    public double getServo3Position() {
        return turretServo3 == null ? Double.NaN : turretServo3.getPosition();
    }

    public double getEncoderVoltage() {
        if (turretEncoder2 == null) return Double.NaN;
        return turretEncoder2.getVoltage();
    }

    public double getAngle() {
        if (RobotStates.CRTurret){
            if (quadEncoder == null) return Double.NaN;
            // deg = switchDeg + encoderSign * (ticks - ticksI) * ticksToDeg
            double deg = NewTurretStuffConstants.switchDeg
                    + NewTurretStuffConstants.encoderSign * (quadEncoder.getCurrentPosition() - ticksI) * ticksToDeg;
            return MathUtils.normalizeRadians(Math.toRadians(deg), false);
        } else {
            if (turretEncoder2 == null) return Double.NaN;
            double encoderRadians = MathUtils.normalizeRadians((TurretConstants.encoderZeroVoltage - getEncoderVoltage()) / turretEncoder2.getMaxVoltage() * 2 * Math.PI, false);
            return MathUtils.normalizeRadians(encoderRadians * TurretConstants.turretRadiansPerServoRadian(), false);
        }
    }

    public double getAngle(AngleUnit unit) {
        return unit.fromRadians(getAngle());
    }

    public double getEncoder2Voltage() {
        return turretEncoder2 == null ? Double.NaN : turretEncoder2.getVoltage();
    }

    public double getEncoder2Angle() {
        if (turretEncoder2 == null) return Double.NaN;
        return MathUtils.normalizeRadians((TurretConstants.encoder2ZeroVoltage - getEncoder2Voltage()) / turretEncoder2.getMaxVoltage() * 2 * Math.PI, false);
    }

    public double getEncoder2Angle(AngleUnit unit) {
        return unit.fromRadians(getEncoder2Angle());
    }

    public enum TurretState {
        MANUAL, CONTINUOUS, SET, CENTER, OFF, DISABLED, TUNING, RIGHTSIDECR, RIGHTSIDE, OPEN, HOMING
    }
}