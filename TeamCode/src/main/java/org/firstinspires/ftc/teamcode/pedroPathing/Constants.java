package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.Encoder;
import com.pedropathing.ftc.localization.constants.TwoWheelConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {

    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(5.0); // placeholder: robot weight in kg

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 3, 1);

    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .leftFrontMotorName("LF")
            .leftRearMotorName("LB")
            .rightFrontMotorName("RF")
            .rightRearMotorName("RB")
            .leftFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.REVERSE);

    public static TwoWheelConstants localizerConstants = new TwoWheelConstants()
            .forwardEncoder_HardwareMapName("LF") // placeholder: see dead wheel port conflict
            .strafeEncoder_HardwareMapName("RF") // placeholder: see dead wheel port conflict
            .forwardEncoderDirection(Encoder.FORWARD) // placeholder: flip to REVERSE if x goes down when pushed forward
            .strafeEncoderDirection(Encoder.FORWARD) // placeholder: flip to REVERSE if y goes down when pushed left
            .forwardTicksToInches(Math.PI * (50.8 / 25.4) / 8192.0)
            .strafeTicksToInches(Math.PI * (50.8 / 25.4) / 8192.0)
            .forwardPodY(0.0) // placeholder: inches LEFT (+) or RIGHT (-) of center
            .strafePodX(0.0) // placeholder: inches FRONT (+) or BACK (-) of center
            .IMU_HardwareMapName("imu")
            .IMU_Orientation(new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.FORWARD,
                    RevHubOrientationOnRobot.UsbFacingDirection.DOWN));

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .twoWheelLocalizer(localizerConstants)
                .build();
    }
}
