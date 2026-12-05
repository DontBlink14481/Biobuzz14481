package org.firstinspires.ftc.teamcode.opmodes.testers.claude;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.utils.constants.HardwareConstants;

@Config
public class TurretTuningConfig {
    public static String MOTOR_NAME = HardwareConstants.turret1;
    // true = REVERSE, same as Turret, so positive power makes the ticks go up
    public static boolean REVERSED = true;

    // has to be more than the power that starts the turret moving
    public static double RELAY_AMPLITUDE = 0.6;
    public static int CYCLES_TO_COLLECT = 6, CYCLES_TO_IGNORE = 2;
    public static double RELAY_TEST_TIMEOUT_S = 15;

    // 213 ticks * 0.422 deg/tick = 90 deg from where the turret starts
    public static double POSITION_TARGET_TICKS = 213;
    // 5 ticks = 2 deg
    public static double POSITION_HYSTERESIS_TICKS = 5;

    public static boolean TUNE_INTEGRAL_TERM = false;
}
