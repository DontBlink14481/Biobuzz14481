package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Subsystem;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.Robot.Goal;
import org.firstinspires.ftc.teamcode.utils.constants.HardwareConstants;
import org.firstinspires.ftc.teamcode.utils.constants.LimelightConstants;

public class Limelight implements Subsystem {

    private final Limelight3A limelight;
    private final ElapsedTime timer = new ElapsedTime();
    private final double[] height = new double[2];
    private final double[] lastSeenMs = {-1e9,-1e9};

    public Limelight(HardwareMap hardwareMap) {
        limelight = hardwareMap.tryGet(Limelight3A.class, HardwareConstants.limelight);
        if (limelight == null) return;
        limelight.pipelineSwitch(LimelightConstants.pipeline);
        limelight.start();
    }

    @Override
    public void periodic() {
        if (limelight == null)
            return;

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) return;

        double seenAtMs = timer.milliseconds() - result.getStaleness();

        double anglerad = Math.toRadians(LimelightConstants.angle);

        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            Goal tagCell = getCell(tag.getFiducialId());
            if (tagCell == null) continue;
            int cell = tagCell.ordinal();

            Position p = tag.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);

            height[cell] = LimelightConstants.camHeightIn + p.z * Math.sin(anglerad) - p.y * Math.cos(anglerad);
            //robot pos won't affect this cuz our z is stationary

            lastSeenMs[cell] = seenAtMs;
        }
    }

    public boolean exists() {
        return limelight != null;
    }

    private Goal getCell(int id) {
        if (Robot.alliance == Robot.Alliance.RED) {
            if (id >= 30 && id <= 33) {
                return Goal.LEFT;
            }
            if (id >= 34 && id <= 37) {
                return Goal.RIGHT;
            }
        }

        if (Robot.alliance == Robot.Alliance.BLUE) {
            if (id >= 38 && id <= 41) {
                return Goal.LEFT;
            }
            if (id >= 42 && id <= 45) {
                return Goal.RIGHT;
            }
        }
        return null;
    }

    public boolean sees(Goal cell) {
        return timer.milliseconds() - lastSeenMs[cell.ordinal()] < LimelightConstants.staleMs;
    }

    public boolean isUp(Goal cell) {
        return sees(cell) && height[cell.ordinal()] > LimelightConstants.upHeightIn;
    }

    public double getHeight(Goal cell) {
        return height[cell.ordinal()];
    }

    public void stop() {
        if (limelight != null) limelight.stop();
    }
}
