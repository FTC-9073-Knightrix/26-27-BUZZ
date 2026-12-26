package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.hardware.RobotConfig;

public class Constants {
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward   = Controller.proportional(0.35705994090540677);
        Controller secondaryTranslationalForward = Controller.proportional(0.13192410734721105);
        Controller primaryTranslationalLateral   = Controller.proportional(0.287547675778763);
        Controller secondaryTranslationalLateral = Controller.proportional(0.10624118278484863);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.023050149375778053));
        c.brake.set(Controller.proportionalFeedforward(0.019592626969411345));

        c.headingFeedback.set(Controller.proportional(0.7900722678971382));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.046156515864946235, 0.005397383323289394));

        c.linearBrakeCoefficients.set(Matrix.diag(0.05329760262822874, 0.060651090732432016));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0024439547322860043, 0.0016151361650832623));

        c.maxAchievableForwardVelocity.set(63.74523023419175);
        c.maxAchievableStrafeVelocity.set(53.99700917756659);
        c.naturalForwardDeceleration.set(45.951334261922995);
        c.naturalStrafeDeceleration.set(65.15692334271128);
    });

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, RobotConfig.createPinpointConfig()),
                new Mecanum(h, RobotConfig.createMecanumConfig()),
                new Foresight(foresightConfig)
        );
    }
}
