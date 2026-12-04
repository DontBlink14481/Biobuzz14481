package org.firstinspires.ftc.teamcode.utils;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class MyTelem {
    public static MultipleTelemetry telemetry;
    public static long intervalMs = 0;
    private static long lastUpdate = 0;
    private static boolean send = true;

    public static void init(Telemetry tm){
        telemetry = new MultipleTelemetry(tm, FtcDashboard.getInstance().getTelemetry());
        intervalMs = 0;
        send = true;
    }
    public static void addData(String key, Object value){
        if (send) telemetry.addData(key, value);
    }
    public static void addLine(String key){
        if (send) telemetry.addLine(key);
    }
    public static void addLine(){
        addLine("");
    }
    public static void update(){
        long now = System.currentTimeMillis();
        if (send) {
            telemetry.update();
            lastUpdate = now;
        }
        send = now - lastUpdate >= intervalMs;
    }

}