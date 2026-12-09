package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class StallDetector {
    private final DcMotorEx motor;
    private final ElapsedTime overTimer = new ElapsedTime();
    private double alertAmps = Double.NaN;
    private boolean stalled = false;

    public StallDetector(DcMotorEx motor) {
        this.motor = motor;
    }

    public double update(double power, double limitAmps, double stallMs, boolean enabled) {
        if (limitAmps != alertAmps) {
            motor.setCurrentAlert(limitAmps, CurrentUnit.AMPS);
            alertAmps = limitAmps;
        }

        if (!enabled) clear();

        boolean jammed = enabled && power > 0 && motor.isOverCurrent();

        if (!jammed) overTimer.reset();

        else if (overTimer.milliseconds() > stallMs) stalled = true;

        return stalled ? 0 : power;
    }

    public void clear() {
        stalled = false;
        overTimer.reset();
    }

    public boolean isStalled() {
        return stalled;
    }
}
