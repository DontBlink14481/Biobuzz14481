package org.firstinspires.ftc.teamcode.utils.constants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class TurretConstants {
    public static double p=1.2, i=0, d=0.09, f=0.31;
    public static double fTolDeg = 0.75;
    public static double forwardPos = 0.5;
    // Turret/servo rotation = (80 / 20) * (26 / 103) = 96 / 103.
    // Assumes 360 degrees of servo travel across positions 0 through 1.
    public static double posPerDeg = (20.0 / 80.0) * (103.0 / 26.0) / 318.338; //0.22 = 90 and 0.5 = 0 done math to find that number

    public static double turretRadiansPerServoRadian() {
        return 1.0 / (360.0 * posPerDeg);
    }

    public static double degreesPerTurretTooth = 360.0 / 103;

    public static double targetAngleTesting = 0;
    public static double tuneSweepDeg = 0;
    public static double tuneSweepPeriodSec = 3;
    public static double testShooterRPM = 2900;

    public static double ticksI = 0;

    public static double distFromCenter = 1.542952; // Inches behind drivetrain center.
}
