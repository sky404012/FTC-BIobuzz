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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
//    public static  FollowerConstants
public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
    c.name.set("pinpoint");
    c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
    c.xPodOffset.set(-9.23079002560593);
    c.yPodOffset.set(1.3116405517097536);
    c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
    c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
    c.globalDistanceUnit.set(DistanceUnit.INCH);
    c.offsetUnits.set(DistanceUnit.INCH);
});
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("LF");
        c.frontRightName.set("RF");
        c.backLeftName.set("LB");
        c.backRightName.set("RB");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2905092327106767);
                Controller secondaryTranslationalForward = Controller.proportional(0.10733539893693207);
                Controller primaryTranslationalLateral = Controller.proportional(0.4052788053807626);
                Controller secondaryTranslationalLateral = Controller.proportional(0.14973968933906687);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.016469922765014335));
                c.brake.set(Controller.proportionalFeedforward(0.013999434350262184));

                c.headingFeedback.set(Controller.proportional(4.411169296001616));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04963430710409043, 0.005424135657383787));

                c.linearBrakeCoefficients.set(Matrix.diag(0.09720491135569649, 0.049792673773399874));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013511158115190386, 0.0014682830089793471));

                c.maxAchievableForwardVelocity.set(72.3957837612563);
                c.maxAchievableStrafeVelocity.set(45.008018093795044);
                c.naturalForwardDeceleration.set(56.476399406017535);
                c.naturalStrafeDeceleration.set(119.52572897430801);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    /**
     * Creates a Follower WITHOUT resetting Pinpoint position/IMU,
     * preserving live hardware tracking across Auto -> TeleOp transitions (even post-stop drift).
     */
    public static Follower createNoReset(HardwareMap h) {
        PinpointConfig noResetConfig = new PinpointConfig(c -> {
            c.name.set("pinpoint");
            c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            c.xPodOffset.set(-9.23079002560593);
            c.yPodOffset.set(1.3116405517097536);
            c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.offsetUnits.set(DistanceUnit.INCH);
            c.resetMode.set(PinpointLocalizer.ResetMode.NONE);
        });
        return new Follower(
                new PinpointLocalizer(h, noResetConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}

