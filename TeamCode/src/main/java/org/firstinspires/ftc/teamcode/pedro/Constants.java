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

public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftfront");
        c.frontRightName.set("rightfront");
        c.backLeftName.set("leftrear");
        c.backRightName.set("rightrear");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-1.567116534616065);
        c.yPodOffset.set(-5.883680929349163);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.21201367501039528);
                Controller secondaryTranslationalForward = Controller.proportional(0.07833338780660896);
                Controller primaryTranslationalLateral = Controller.proportional(0.2512659424820303);
                Controller secondaryTranslationalLateral = Controller.proportional(0.09283605179747449);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.021717475621619454));
                c.brake.set(Controller.proportionalFeedforward(0.018459854278376535));

                c.headingFeedback.set(Controller.proportional(3.699960271244109));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.035633665038409396, 0.00931978715606848));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07511849492370738, 0.055979166014357463));
                c.quadraticBrakeCoefficients.set(Matrix.diag(7.704716924262232E-4, 0.0012510990848278534));

                c.maxAchievableForwardVelocity.set(47.62073190350503);
                c.maxAchievableStrafeVelocity.set(39.786223234535946);
                c.naturalForwardDeceleration.set(34.41268431883053);
                c.naturalStrafeDeceleration.set(64.73962227533566);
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