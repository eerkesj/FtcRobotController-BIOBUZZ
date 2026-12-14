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
import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * Builds the Pedro Pathing follower for the SWYFT mecanum drive and the goBILDA Pinpoint.
 *
 * <p>Run Pedro's AutoTune (the {@code tuning} dependency) and paste its output over the
 * Foresight numbers below before you trust a path in a match. The gains here are round
 * and gentle on purpose, so an untuned robot does not oscillate across the field.
 * The vendor rates the 110 mm SWYFT drive at 8.2 ft/s. That number is not used here;
 * the velocity caps are a software limit for the first tests.
 *
 * <p>Pinpoint pod offsets are 0. The design CAD put the forward pod near (-1.72, -1.2) in
 * and the strafe pod near (-2.5, 0.98) in, as points on the robot. Pedro wants a single
 * offset distance for each pod from the center of rotation, which is a different number.
 * Measure them (AutoTune's pinpoint test, or a ruler) and write them in {@code xPodOffset}
 * and {@code yPodOffset}. Leaving them at 0 will make the pose drift.
 */
public final class Constants {
    private Constants() {}

    public static Follower create(HardwareMap hardwareMap) {
        PinpointConfig localizer = new PinpointConfig(config -> {
            config.name.set(RobotConstants.PINPOINT);
            // TODO(robot): the pinpoint tuner will flip these. FORWARD is only a starting guess.
            config.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            config.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            // TODO(robot): measure. 0 is "not measured", and localization will be wrong until you change it.
            config.xPodOffset.set(0.0);
            config.yPodOffset.set(0.0);
            config.offsetUnits.set(DistanceUnit.INCH);
            config.globalDistanceUnit.set(DistanceUnit.INCH);
            // The robot's odometry pods are goBILDA 4-bar pods. Change this if you swap in swing-arm pods.
            config.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            // NONE skips the IMU recalibration. A spinning flywheel can shake that calibration.
            // If the heading is wrong at the start of auto, switch this to RECALIBRATE_IMU
            // and let the robot sit still during init.
            config.resetMode.set(PinpointLocalizer.ResetMode.NONE);
        });

        MecanumConfig drive = new MecanumConfig(config -> {
            config.frontLeftName.set(RobotConstants.FRONT_LEFT);
            config.backLeftName.set(RobotConstants.BACK_LEFT);
            config.frontRightName.set(RobotConstants.FRONT_RIGHT);
            config.backRightName.set(RobotConstants.BACK_RIGHT);
            config.frontLeftDirection.set(direction(RobotConstants.REVERSE_FRONT_LEFT));
            config.backLeftDirection.set(direction(RobotConstants.REVERSE_BACK_LEFT));
            config.frontRightDirection.set(direction(RobotConstants.REVERSE_FRONT_RIGHT));
            config.backRightDirection.set(direction(RobotConstants.REVERSE_BACK_RIGHT));
            config.manualBrakeMode.set(true);
        });

        ForesightConfig foresight = new ForesightConfig(config -> {
            // TODO(tune): replace this whole block with AutoTune output.
            config.forwardTranslational.set(Controller.proportional(0.04));
            config.strafeTranslational.set(Controller.proportional(0.04));
            config.headingFeedback.set(Controller.proportional(0.8));
            config.coast.set(Controller.proportionalFeedforward(0.01));
            config.brake.set(Controller.proportionalFeedforward(0.01));
            config.linearBrakeCoefficients.set(Matrix.diag(0.04, 0.04));
            config.quadraticBrakeCoefficients.set(Matrix.diag(0.001, 0.001));
            config.headingBrakeCoefficients.set(Vector2D.cartesian(0.02, 0.002));
            // Inches per second and inches per second squared. Caps, not measurements.
            config.maxAchievableForwardVelocity.set(48.0);
            config.maxAchievableStrafeVelocity.set(36.0);
            config.naturalForwardDeceleration.set(40.0);
            config.naturalStrafeDeceleration.set(40.0);
        });

        return new Follower(
                new PinpointLocalizer(hardwareMap, localizer),
                new Mecanum(hardwareMap, drive),
                new Foresight(foresight));
    }

    private static DcMotorSimple.Direction direction(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }
}
