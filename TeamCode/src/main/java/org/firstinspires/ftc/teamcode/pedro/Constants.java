package org.firstinspires.ftc.teamcode.pedro;

import org.firstinspires.ftc.teamcode.utils.constants.HardwareConstants;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Config
public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(HardwareConstants.lf);
        c.frontRightName.set(HardwareConstants.rf);
        c.backLeftName.set(HardwareConstants.lb);
        c.backRightName.set(HardwareConstants.rb);
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(false);
//        c.voltageCompensation.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(HardwareConstants.pinpoint);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-4.357901745893824);
        c.yPodOffset.set(-2.1046647499865436);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
        c.resetMode.set(PinpointLocalizer.ResetMode.RESET_AND_RECALIBRATE_IMU);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3240114357675219);
                Controller secondaryTranslationalForward = Controller.proportional(0.11971356777108366);
                Controller primaryTranslationalLateral = Controller.proportional(0.44029411782608135);
                Controller secondaryTranslationalLateral = Controller.proportional(0.16267691166123194);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012616567264926284));
                c.brake.set(Controller.proportionalFeedforward(0.010724082175187341));

                c.headingFeedback.set(Controller.proportional(2.424221598407233));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03588032228609789, 0.004464428394220045));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08765404094639445, 0.05444525616711064));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001333868568698092, 0.001363222615900077));

                c.maxAchievableForwardVelocity.set(84.6224784382483);
                c.maxAchievableStrafeVelocity.set(62.553793156806115);
                c.naturalForwardDeceleration.set(40.11640624150893);
                c.naturalStrafeDeceleration.set(96.22076182258779);
            }
    );
}