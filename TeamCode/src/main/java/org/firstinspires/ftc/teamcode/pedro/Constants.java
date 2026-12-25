package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.CoaxialPod;
import com.pedropathing.revhub.drivetrains.CoaxialPodConfig;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.drivetrains.SwerveConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.pedro.swerve.CyberTigersSwerve;
import org.firstinspires.ftc.teamcode.pedro.swerve.SwervePIDFController;

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                createDrivetrain(h),
                new Foresight(foresightConfig)
        );
    }

    public static Drivetrain createDrivetrain(HardwareMap h) {
        if (RobotConfig.isMecanumChassis()) {
            return new Mecanum(h, mecanumConfig);
        }
        else {
            CoaxialPod leftFrontPod = new CoaxialPod(h, leftFront);
            CoaxialPod rightFrontPod = new CoaxialPod(h, rightFront);
            CoaxialPod leftBackPod = new CoaxialPod(h, leftBack);
            CoaxialPod rightBackPod = new CoaxialPod(h, rightBack);
            return new CyberTigersSwerve(h, swerveConfig,
                leftFrontPod, rightFrontPod, leftBackPod, rightBackPod);
        }
    }

    public static MecanumConfig mecanumConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("front_left_drive");
        c.frontRightName.set("front_right_drive");
        c.backLeftName.set("back_left_drive");
        c.backRightName.set("back_right_drive");
        c.frontLeftDirection.set(RobotConfig.getMecanumFrontLeftMotorDirection());
        c.frontRightDirection.set(RobotConfig.getMecanumFrontRightMotorDirection());
        c.backLeftDirection.set(RobotConfig.getMecanumBackLeftMotorDirection());
        c.backRightDirection.set(RobotConfig.getMecanumBackRightMotorDirection());
        c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(RobotConfig.getXPodOffset());
        c.yPodOffset.set(RobotConfig.getYPodOffset());
        c.xPodDirection.set(RobotConfig.getXPodDirection());
        c.yPodDirection.set(RobotConfig.getYPodDirection());
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.MM);
    });

    public static ForesightConfig foresightConfig = RobotConfig.getForesightConfig();

    public static SwerveConfig swerveConfig = new SwerveConfig(
        c -> {
            c.zeroPowerBehavior.set(SwerveConfig.ZeroPowerBehavior.IGNORE_ANGLE_CHANGES);
            c.manualBrakeMode.set(true);
            c.voltageCompensation.set(false);
        }
    );

    public static CoaxialPodConfig leftFront = RobotConfig.getLeftFrontCoaxialPodConfig();
    public static CoaxialPodConfig rightFront = RobotConfig.getRightFrontCoaxialPodConfig();
    public static CoaxialPodConfig leftBack = RobotConfig.getLeftBackCoaxialPodConfig();
    public static CoaxialPodConfig rightBack = RobotConfig.getRightBackCoaxialPodConfig();
}