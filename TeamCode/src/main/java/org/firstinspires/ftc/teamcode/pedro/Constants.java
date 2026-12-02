package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.TwoWheelLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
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

    public static TwoWheelConfig localizerConfig = new TwoWheelConfig(c -> {
        c.xPodName.set("motorEsquerdaF");
        c.yPodName.set("motorDireitaF");
        c.imuName.set("imu");
        c.xPodOffset.set(-0.3765268412856786);
        c.yPodOffset.set(-0.09684972104911664);
        c.forwardTicksToInches.set(0.0019560042534836077);
        c.strafeTicksToInches.set(0.0022555745426215312);
        c.xPodDirection.set(Encoder.FORWARD);
        c.yPodDirection.set(Encoder.REVERSE);
        c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.FORWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.RIGHT
        )));
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.4501219479092593);
                Controller secondaryTranslationalForward = Controller.proportional(0.16630803227250993);
                Controller primaryTranslationalLateral = Controller.proportional(0.1430750042356823);
                Controller secondaryTranslationalLateral = Controller.proportional(0.4223356705384432);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012482266345736692));
                c.brake.set(Controller.proportionalFeedforward(0.010609926393876187));

                c.headingFeedback.set(Controller.proportional(1.6180339887));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.11471173914352052, -0.0015396883232062406));

                c.linearBrakeCoefficients.set(Matrix.diag(0.04916704676264735, 0.05450230160476079));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0028469880724723727, 0.0017564228111716534));

                c.maxAchievableForwardVelocity.set(74.69235390599512);
                c.maxAchievableStrafeVelocity.set(61.19238738369213);
                c.naturalForwardDeceleration.set(33.82511978745423);
                c.naturalStrafeDeceleration.set(90.59364800234411);
            }
    );
    public static Follower create(HardwareMap h) {
        return new Follower(
                new TwoWheelLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

}