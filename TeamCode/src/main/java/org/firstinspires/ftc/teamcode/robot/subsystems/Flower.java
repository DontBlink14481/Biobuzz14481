package org.firstinspires.ftc.teamcode.robot.subsystems;

import org.firstinspires.ftc.teamcode.utils.Writes;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.Subsystem;

import org.firstinspires.ftc.teamcode.utils.constants.FlowerConstants;
import org.firstinspires.ftc.teamcode.utils.constants.HardwareConstants;
import org.firstinspires.ftc.teamcode.utils.constants.RobotStates;

public class Flower implements Subsystem {

    private final Servo flowerServo;

    public Flower(HardwareMap hardwareMap) {
        flowerServo = hardwareMap.get(Servo.class, HardwareConstants.flower);
    }

    @Override
    public void periodic() {
        setState(RobotStates.flowerState);
    }

    public void setState(FlowerState state) {
        if (state == null) return;
//        if(state == RobotStates.flowerState) return;
        RobotStates.flowerState = state;

        switch (state) {
            case ON:
                Writes.position(flowerServo, FlowerConstants.on);
                break;
            case OFF:
                Writes.position(flowerServo, FlowerConstants.off);
                break;
        }
    }

    public enum FlowerState {
        ON, OFF
    }
}
