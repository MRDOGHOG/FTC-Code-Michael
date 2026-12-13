package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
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
 * Pedro Pathing v3 setup: drivetrain + Pinpoint localizer + Foresight path follower.
 *
 * Almost every number here is a starting point taken from 479's robot
 * (github.com/fusion479/decode, which uses Pedro v2). They are NOT measured on our robot.
 * Run the Mecanum, Pinpoint and Foresight tuners and replace them before trusting any path.
 */
public class Constants {

    // Motor names are ours (they match FissionRobot). 479 uses leftFront/leftRear/rightFront/rightRear.
    // ROBOT-SPECIFIC: directions depend on how our motors are mounted. Check with the Mecanum Tuner.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeft");
        c.backLeftName.set("backLeft");
        c.frontRightName.set("frontRight");
        c.backRightName.set("backRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    // ROBOT-SPECIFIC: the pod offsets, directions and device name depend on where our pods are
    // mounted and on our Robot Controller config. Measure them / run the Pinpoint Tuner.
    // 479's forwardPodY maps to xPodOffset and strafePodX to yPodOffset (both versions pass them
    // to Pinpoint setOffsets in that order).
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("odo");
        c.xPodOffset.set(2.95);
        c.yPodOffset.set(-3.09);
        c.offsetUnits.set(DistanceUnit.INCH);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
    });

    // ROBOT-SPECIFIC: every Foresight value depends on our robot's weight, motors and wheels.
    // Run the Foresight Tuner (after the Mecanum and Pinpoint tuners) and paste what it prints here.
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        // 479 headingPIDFCoefficients(0.8, 0, 0.02, 0.03); their F term has no direct match, not copied.
        c.headingFeedback.set(Controller.pid(0.8, 0, 0.02));
        // 479 has one translationalPIDFCoefficients(0.1, 0, 0.01, 0.05) for both axes; F not copied.
        c.forwardTranslational.set(Controller.pid(0.1, 0, 0.01));
        c.strafeTranslational.set(Controller.pid(0.1, 0, 0.01));

        // 479 xVelocity / yVelocity
        c.maxAchievableForwardVelocity.set(73.314);
        c.maxAchievableStrafeVelocity.set(59.8314);
        // 479 forward/lateralZeroPowerAcceleration (v3 stores the size, without the minus sign)
        c.naturalForwardDeceleration.set(30.8165395246);
        c.naturalStrafeDeceleration.set(59.07927183968);

        // 479 PathConstraints(0.99, 100, 1, 1): path done at t >= 0.99, 100 ms timeout, braking strength 1
        c.parametricTConstraint.set(0.01); /* = 1 - 0.99 */
        c.timeoutConstraint.set(100.0);
        c.brakeAggression.set(1.0);

        // Required by Foresight, but Pedro v2 (and so 479) has no equivalent. These are rough
        // starting values so create() works; replace them with the Foresight Tuner's output.
        // coast/brake: the tuner's formula (kV = 1 / velocity-per-power, brake = 0.85 * kV),
        // using 479's full-power forward velocity.
        c.coast.set(Controller.proportionalFeedforward(1.0 / 73.314));
        c.brake.set(Controller.proportionalFeedforward(0.85 / 73.314));
        // Braking distance = linear * v + quadratic * v^2. Uses 479's coasting deceleration
        // (v^2 / (2 * decel)), which overestimates the distance, so the robot starts braking early.
        c.linearBrakeCoefficients.set(Matrix.diag(0.0, 0.0));
        c.quadraticBrakeCoefficients.set(Matrix.diag(
                1.0 / (2 * 30.8165395246), 1.0 / (2 * 59.07927183968)));
        // No source at all for heading braking: a small guess.
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0, 0.05));
    });

    public static Drivetrain createDrivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    public static Localizer createLocalizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, localizerConfig);
    }

    public static Algorithm createAlgorithm() {
        return new Foresight(foresightConfig);
    }

    public static Follower create(HardwareMap h) {
        return new Follower(createLocalizer(h), createDrivetrain(h), createAlgorithm());
    }
}
