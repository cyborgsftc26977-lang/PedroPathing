package org.firstinspires.ftc.teamcode.pedro;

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

public class    Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("motorEsquerdaF");
        c.frontRightName.set("motorDireitaF");
        c.backLeftName.set("motorEsquerdaT");
        c.backRightName.set("motorDireitaT");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-1.019452538077287);
        c.yPodOffset.set(0.1812561853664128);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.44192544953386736);
                Controller secondaryTranslationalForward = Controller.proportional(0.1632796451372728);
                Controller primaryTranslationalLateral = Controller.proportional(0.9241938451206679);
                Controller secondaryTranslationalLateral = Controller.proportional(0.34146493085773244);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01158288347411412));
                c.brake.set(Controller.proportionalFeedforward(0.009845450952997001));

                c.headingFeedback.set(Controller.proportional(7.085577343444988));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.08237424672935863, 0.004922518956515003));

                c.linearBrakeCoefficients.set(Matrix.diag(0.16757643354938653, 0.06919657911491736));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0012161997862613712, 0.002383102219657998));

                c.maxAchievableForwardVelocity.set(78.22013262040085);
                c.maxAchievableStrafeVelocity.set(61.84846225623089);
                c.naturalForwardDeceleration.set(39.7178297225755);
                c.naturalStrafeDeceleration.set(81.76347316578733);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

}