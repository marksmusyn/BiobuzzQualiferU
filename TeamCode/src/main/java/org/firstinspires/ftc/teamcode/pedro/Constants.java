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

/**
 * Pedro Pathing 3 configuration for the 10" x 17" BioBuzz robot (4-motor mecanum drivetrain
 * matching BioBuzzStarterbotTeleopMecanum + 2-pod goBILDA Pinpoint odometry).
 *
 * <p>Before competition, run AutoTune at http://192.168.43.1:10158 (MecanumTuner ->
 * PinpointTuner -> ForesightTuner) and paste the generated configs below.
 */
public class Constants {

    /**
     * Drivetrain motor names and directions matching BioBuzzStarterbotTeleopMecanum.java.
     */
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFrontDrive");
        c.backLeftName.set("leftBackDrive");
        c.frontRightName.set("rightFrontDrive");
        c.backRightName.set("rightBackDrive");

        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

        c.manualBrakeMode.set(true);
    });

    /**
     * goBILDA Pinpoint Odometry Computer configuration (2 dead-wheel pods).
     *
     * <p>HardwareMap name defaults to "odo" (matching SensorGoBildaPinpointExample.java).
     * Replace xPodOffset, yPodOffset, podType, and directions with the values produced by
     * PinpointTuner in AutoTune.
     */
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("odo");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.offsetUnits.set(DistanceUnit.INCH);

        // Placeholder offsets (inches from robot center of rotation) — tune via PinpointTuner!
        // X pod = forward pod sideways offset (+left / -right)
        // Y pod = strafe pod forward offset (+forward / -backward)
        c.xPodOffset.set(-3.307);  // -84.0 mm
        c.yPodOffset.set(-6.614);  // -168.0 mm

        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
    });

    /**
     * Pedro Pathing 3 Foresight PID + feedforward + braking configuration.
     *
     * <p>These are safe starter PID values. Run ForesightTuner in AutoTune and paste the
     * robot-specific output here for fastest, sharpest path following.
     */
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        // Piecewise translational PID controllers (higher gain far from path, smoother near target)
        Controller primaryTranslationalForward = Controller.proportional(0.25);
        Controller secondaryTranslationalForward = Controller.proportional(0.10);
        Controller primaryTranslationalLateral = Controller.proportional(0.25);
        Controller secondaryTranslationalLateral = Controller.proportional(0.10);

        c.forwardTranslational.set(
                Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward)
        );
        c.strafeTranslational.set(
                Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral)
        );

        // Feedforward velocity and braking controllers
        c.coast.set(Controller.proportionalFeedforward(0.011));
        c.brake.set(Controller.proportionalFeedforward(0.009));

        // Heading PID controller
        c.headingFeedback.set(Controller.proportional(3.5));

        // System-dynamics braking coefficients (replace with ForesightTuner values)
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.056, 0.0064));
        c.linearBrakeCoefficients.set(Matrix.diag(0.106, 0.087));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015, 0.0014));

        c.maxAchievableForwardVelocity.set(60.0);
        c.maxAchievableStrafeVelocity.set(45.0);
        c.naturalForwardDeceleration.set(75.0);
        c.naturalStrafeDeceleration.set(85.0);

        // Conservative speed cap until ForesightTuner has been run on this chassis
        c.maxPathSpeed.set(0.75);

        // End constraints for reliable autonomous transitions (inches / radians / ms)
        c.translationalConstraint.set(1.0);
        c.headingConstraint.set(Math.toRadians(2.5));
        c.velocityConstraint.set(2.0);
        c.timeoutConstraint.set(300.0);
    });

    /**
     * Builds a Pedro Pathing 3 Follower wired to Pinpoint odometry, Mecanum drive, and Foresight PID.
     */
    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
