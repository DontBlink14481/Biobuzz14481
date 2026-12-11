package org.firstinspires.ftc.teamcode.utils.constants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class IntakeConstants {

    public static double inPower = 1.0, outPower = -0.8;
    public static double transferInPower = 1, transferOutPower = -0.5;
    public static double intakeCurrentLimit = 8, transferCurrentLimit = 8;
    public static double stallMs = 500;

    public static double pollenPos = 0.65, nectarPos = 0.50;
    public static double nectarConfirmMs = 30;
    public static int nectarDelayMs = 250;
    public static double servoMoveMs = 150;
    public static double holdMaxMs = 1000;
    public static double feedPerPiece = 400;

}
