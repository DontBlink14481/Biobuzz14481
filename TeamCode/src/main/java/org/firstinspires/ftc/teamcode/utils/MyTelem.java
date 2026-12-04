package org.firstinspires.ftc.teamcode.utils;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class MyTelem {
    public static MultipleTelemetry telemetry;
    public static void init(Telemetry tm){
        telemetry = new MultipleTelemetry(tm, FtcDashboard.getInstance().getTelemetry());
    }
    public static void addData(String key, Object value){
        telemetry.addData(key, value);
    }
    public static void addLine(String key){ //just made some small changes to a bunch of things
        telemetry.addLine(key);
    }
    public static void addLine(){
        addLine("");
    }
    public static double sendMs = 100;
    private static final ElapsedTime sendTimer = new ElapsedTime();

    // send at most every sendMs, drop the lines in between
    public static void update(){
        if (sendTimer.milliseconds() < sendMs) {
            telemetry.clear();
            return;
        }
        sendTimer.reset();
        telemetry.update();
    }

}
