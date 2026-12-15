package org.firstinspires.ftc.teamcode.pedropathing;

import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    public static PathConstraints pathConstraints = new PathConstraints(
            0.99,
            100,
            1,
            1);

    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(11.8) // unit = kg
            .forwardZeroPowerAcceleration(-40.443593609141494)
            .lateralZeroPowerAcceleration(-61.34546046201595)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.037, 0, 0.005, 0.025));

    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .rightFrontMotorName("rf_drive")
            .rightRearMotorName("rb_drive")
            .leftRearMotorName("lb_drive")
            .leftFrontMotorName("lf_drive")
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .xVelocity(96.63297782357284)
            .yVelocity(76.49313378521776);

    // goBILDA Pinpoint localizer (2 dead wheels plugged into the Pinpoint, which also provides heading)
    public static PinpointConstants localizerConstants = new PinpointConstants()
            .hardwareMapName("imu")  // Name of the Pinpoint in the robot configuration
            .distanceUnit(DistanceUnit.INCH)
            .forwardPodY(2.2803937)  // Y distance (inches) of forward pod from center of rotation (left is +)
            .strafePodX(4.80315)     // X distance (inches) of strafe pod from center of rotation (forward is +)
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
                .build();
    }
}