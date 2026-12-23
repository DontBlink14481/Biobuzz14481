package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Subsystem;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot.PedroState;
import org.firstinspires.ftc.teamcode.utils.Writes;
import org.firstinspires.ftc.teamcode.utils.constants.HardwareConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotConstants;

public class Drivetrain implements Subsystem {
    private final HardwareMap hardwareMap;
    private DcMotorEx lf, lb, rf, rb;
    private boolean holding, justReleased;
    private boolean cacheWrites;
    private final Follower follower;
    private Velocity fieldVelocity = Velocity.zero();
    private boolean driveStopped;

    public Drivetrain(HardwareMap hardwareMap, boolean useFollower) {
        this.hardwareMap = hardwareMap;
        follower = useFollower ? Constants.create(hardwareMap) : null;
    }

    public void initManual() {
        initManual(true);
        Constants.drivetrainConfig.manualBrakeMode.set(true);
    }

    public void initManual(boolean cacheWrites) {
        this.cacheWrites = cacheWrites;
        lf = initMotor(HardwareConstants.lf, DcMotorSimple.Direction.REVERSE);
        lb = initMotor(HardwareConstants.lb, DcMotorSimple.Direction.REVERSE);
        rf = initMotor(HardwareConstants.rf, DcMotorSimple.Direction.FORWARD);
        rb = initMotor(HardwareConstants.rb, DcMotorSimple.Direction.FORWARD);
    }

    private DcMotorEx initMotor(String name, DcMotorSimple.Direction direction) {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return motor;
    }

    public boolean isHolding() {
        return holding;
    }

    public void driveOrHold(double forward, double strafe, double turn, boolean hold) {
        boolean wasHolding = holding;
        if (hold && !holding) hold(pose());
        if (!hold && holding) stop();

        // Match the original teleops: refresh all cached outputs one loop after release.
        if (justReleased) Writes.clear();
        justReleased = !hold && wasHolding;
        if (!holding) drive(forward, strafe, turn, 1);
    }

    public void driveFieldCentric(double forward, double strafe, double turn) {
        double heading = pose().heading();
        double cos = Math.cos(heading), sin = Math.sin(heading);
        drive(forward * cos - strafe * sin, strafe * cos + forward * sin, turn, 1);
    }

    public void drive(double forward, double strafe, double turn, double scale) {
        if (lf == null) initManual();
        if (holding) stop();

        strafe *= 1.1;
        double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1) / scale;
        power(lf, (forward + strafe + turn) / denominator);
        power(lb, (forward - strafe + turn) / denominator);
        power(rf, (forward - strafe - turn) / denominator);
        power(rb, (forward + strafe - turn) / denominator);
    }

    private void power(DcMotorEx motor, double power) {
        if (cacheWrites) Writes.power(motor, power);
        else motor.setPower(power);
    }

    public Pose updatePose() {
        if (follower == null) {
            fieldVelocity = Velocity.zero();
            return RobotConstants.centerPose.pose();
        }
        follower.update();
        Pose pose = follower.pose();
        fieldVelocity = follower.velocity();
        return pose;
    }

    public boolean shouldUpdatePose(PedroState state) {
        if (follower == null || state == PedroState.ENABLED) {
            driveStopped = false;
            return true;
        }

        fieldVelocity = Velocity.zero();
        if (!driveStopped) {
            follower.drivetrain.stop();
            driveStopped = true;
        }
        return false;
    }

    public void setPose(Pose pose) {
        if (follower != null) follower.setPose(pose);
    }

    public void hold(Pose pose) {
        if (follower == null) return;
        follower.hold(pose);
        holding = true;
    }

    public void stop() {
        if (follower != null) follower.stop();
        holding = false;
    }

    public FollowPathCommand followPathCommand(Path path) {
        if (follower == null) throw new IllegalStateException("Path following requires a follower");
        FollowPathCommand command = new FollowPathCommand(follower, path);
        command.addRequirements(this);
        return command;
    }

    public Pose pose() {
        return follower == null ? RobotConstants.centerPose.pose() : follower.pose();
    }

    public Velocity fieldVelocity() {
        return fieldVelocity;
    }
}
