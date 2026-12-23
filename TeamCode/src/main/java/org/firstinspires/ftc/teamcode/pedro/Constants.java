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

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.32920358224113677);
                Controller secondaryTranslationalForward = Controller.proportional(0.12163192715637541);
                Controller primaryTranslationalLateral = Controller.proportional(0.5287907140851826);
                Controller secondaryTranslationalLateral = Controller.proportional(0.19537403930636701);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011978436564765924));
                c.brake.set(Controller.proportionalFeedforward(0.010181671080051035));

                c.headingFeedback.set(Controller.proportional(5.284498328400358));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05034886766385929, 0.005052504208277901));

                c.linearBrakeCoefficients.set(Matrix.diag(0.1170944760746984, 0.08975778746913));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0012535264838034353, 0.0010881819368159069));

                c.maxAchievableForwardVelocity.set(78.15089466960762);
                c.maxAchievableStrafeVelocity.set(63.64086418446993);
                c.naturalForwardDeceleration.set(25.19670643405415);
                c.naturalStrafeDeceleration.set(63.05189640160235);

                c.maxPathSpeed.set(1.0);
            }
    );

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(0.9055118);
        c.yPodOffset.set(-5.206452016755352);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("flmotor");
        c.frontRightName.set("frmotor");
        c.backLeftName.set("blmotor");
        c.backRightName.set("brmotor");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}