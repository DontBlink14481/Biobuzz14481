package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.firstinspires.ftc.teamcode.utils.constants.TurretConstants.degreesPerTurretTooth;
import static org.firstinspires.ftc.teamcode.utils.constants.TurretConstants.forwardPos;
import static org.firstinspires.ftc.teamcode.utils.constants.TurretConstants.posPerDeg;
import static org.firstinspires.ftc.teamcode.utils.constants.TurretConstants.targetAngleTesting;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Subsystem;
import com.seattlesolvers.solverslib.util.MathUtils;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;
import org.firstinspires.ftc.teamcode.utils.constants.TurretConstants;


public class Turret implements Subsystem {
    public static Pose pose = new Pose(0, 0, 0);
    private boolean posePrepared;
    public static double turretOffset = 0;
    public double targetAngleRad = 0;
    private double manualPosition = 0.5;
    private double lastPosition = Double.NaN;
    private final Servo turretServoLeft; //look at robot from the intake side
    private final Servo turretServoRight;

    public Turret(HardwareMap hardwareMap) {
        turretServoLeft = hardwareMap.get(Servo.class, "turretLeft");
        turretServoLeft.setDirection(Servo.Direction.REVERSE);

        turretServoRight = hardwareMap.get(Servo.class, "turretRight");
        turretServoRight.setDirection(Servo.Direction.REVERSE);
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
        }
        posePrepared = false;

        setState(RobotStates.turretState);
    }

    private void setState(TurretState state) {
        if (state == null) return;
        if (RobotStates.turretState == TurretState.DISABLED && state != TurretState.DISABLED) return;
        RobotStates.turretState = state;
        calculateTurret();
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
                setAngle(0);
                break;
            case RIGHTSIDE:
                setAngle(Math.toRadians(-90));
                break;
            default:
                break;
        }
    }

    private void calculateTurret() {
        Pose aim = Robot.getAimPose();
        Pose effectivePose = Robot.effectivePose;
        double targetFieldHeading = Math.atan2(aim.y() - effectivePose.y(), aim.x() - effectivePose.x());
        targetAngleRad = MathUtils.normalizeRadians(targetFieldHeading - effectivePose.heading(), false);
    }

    private void setAngle(double radians) {
        double degrees = Math.toDegrees(MathUtils.normalizeRadians(radians, false));
        setPosition(forwardPos + degrees * posPerDeg);
    }

    private void setPosition(double position) {
        double clippedPosition = Range.clip(position, 0, 1);
        if (Math.abs(clippedPosition - lastPosition) < 0.001) return;
        lastPosition = clippedPosition;
        turretServoLeft.setPosition(clippedPosition);
        turretServoRight.setPosition(clippedPosition);
    }

    public void setManualPosition(double position) {
        manualPosition = Range.clip(position, 0, 1);
    }

    public double getTargetAngle() {
        return targetAngleRad;
    }

    public double getAngle() {
        if (Double.isNaN(lastPosition)) return 0;
        return Math.toRadians((lastPosition - forwardPos) / posPerDeg);
    }

    public enum TurretState {
        MANUAL, CONTINUOUS, SET, CENTER, OFF, DISABLED, TUNING, RIGHTSIDE
    }
}
