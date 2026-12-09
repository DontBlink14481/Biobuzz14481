package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.HashMap;
import java.util.Map;

public class Writes { //hardware cashing
    public static double powerTolerance = 0.01, positionTolerance = 0.004;
    private static final Map<Object, Double> last = new HashMap<>();

    public static void clear() {
        last.clear();
    }

    public static void power(DcMotorSimple device, double power) {
        Double prev = last.get(device);
        if (prev != null && Math.abs(power - prev) < powerTolerance && Math.signum(power) == Math.signum(prev)) return;
        last.put(device, power);
        device.setPower(power);
    }

    public static void position(Servo servo, double position) {
        Double prev = last.get(servo);
        if (prev != null && Math.abs(position - prev) < positionTolerance) return;
        last.put(servo, position);
        servo.setPosition(position);
    }
}
