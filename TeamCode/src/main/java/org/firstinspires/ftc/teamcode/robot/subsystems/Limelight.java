package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Subsystem;
import com.skeletonarmy.marrow.TimerEx;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.Robot.Goal;
import org.firstinspires.ftc.teamcode.utils.constants.HardwareConstants;
import org.firstinspires.ftc.teamcode.utils.constants.LimelightConstants;

import java.util.concurrent.TimeUnit;

public class Limelight implements Subsystem {

    public final Limelight3A limelight;
    public int pipeline = -1;

    public Hive[] hives = new Hive[] {new Hive(), new Hive()};

    public Limelight(HardwareMap hardwareMap) {
        limelight = hardwareMap.tryGet(Limelight3A.class, HardwareConstants.limelight);
        if (limelight == null) return;
        pipeline = Robot.alliance.ordinal();
        limelight.pipelineSwitch(pipeline);
        limelight.start();
    }

    @Override
    public void periodic() {
        if (limelight == null) return;

        int wanted = LimelightConstants.manualPipeline ? LimelightConstants.pipeline : Robot.alliance.ordinal();
        if (wanted != pipeline && limelight.pipelineSwitch(wanted)) pipeline = wanted;
        if (limelight.pipelineSwitch(wanted)) pipeline = wanted;

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getFiducialResults().size() > LimelightConstants.tagThreshold) return;

        hives[Robot.alliance.ordinal()].down = Robot.goal;
        hives[Robot.alliance.ordinal()].timer.restart();
    }

    public boolean exists() {
        return limelight != null;
    }

    public boolean isDown() {
        return hives[Robot.alliance.ordinal()].lastSeenMs() < LimelightConstants.staleMs;
    }

    public void stop() {
        if (limelight != null) limelight.stop();
    }

    public static class Hive {
        public Goal down;
        private final TimerEx timer = new TimerEx(TimeUnit.MILLISECONDS);

        public double lastSeenMs() {
            if (!timer.isOn()) return Double.POSITIVE_INFINITY;
            return timer.getElapsed();
        }
    }
}
