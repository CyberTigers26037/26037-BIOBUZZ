package org.firstinspires.ftc.teamcode.config;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.CoaxialPodConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Device;

import org.firstinspires.ftc.teamcode.pedro.swerve.SwervePIDFController;

public class RobotConfig {
    private static boolean initialized;
    private static final String ROBOT_SERIAL_COACH_ANTHONY_PROGRAMMING_CHASSIS  = "b59fde0caa12667d";
    private static final String ROBOT_SERIAL_COACH_ANTHONY_BIOBUZZ_REPLICA      = "5838f408422f581c";
    private static final String ROBOT_SERIAL_MILLENNIUM_STARTER_BOT             = "778b24ef81a00538";
    private static final String ROBOT_SERIAL_MILLENNIUM_SWERVE                  = "ac1efd2e2277e17f";

    private static String robotName = "Unknown";

    private static boolean isSwerveChassis;
    private static boolean isMecanumChassis;
    private static double xPodOffset;
    private static double yPodOffset;
    private static DcMotorSimple.Direction mecanumFrontLeftMotorDirection;
    private static DcMotorSimple.Direction mecanumBackLeftMotorDirection;
    private static DcMotorSimple.Direction mecanumBackRightMotorDirection;
    private static DcMotorSimple.Direction mecanumFrontRightMotorDirection;
    private static GoBildaPinpointDriver.EncoderDirection xPodDirection;
    private static GoBildaPinpointDriver.EncoderDirection yPodDirection;
    private static ForesightConfig foresightConfig;

    private static CoaxialPodConfig leftFrontCoaxialPodConfig;
    private static CoaxialPodConfig rightFrontCoaxialPodConfig;
    private static CoaxialPodConfig leftBackCoaxialPodConfig;
    private static CoaxialPodConfig rightBackCoaxialPodConfig;

    private static double scrabblerRetractPosition = 0.0;
    private static double scrabblerExtendPosition = 396.0;
    private static double scrabblerZeroPosition = 0.0; // DO NOT CHANGE
    private static double turretOffsetAngle = 0;
    private static boolean hasNewLauncher = true;


    @SuppressWarnings("unused")
    public static String getRobotName() {
        init();

        return robotName;
    }

    private static void init() {
        if (initialized) return;

        String robotSerialNumber = Device.getSerialNumberOrUnknown();

        switch (robotSerialNumber) {
            case ROBOT_SERIAL_COACH_ANTHONY_PROGRAMMING_CHASSIS:
                initCoachAnthonyProgrammingChassisRobot();
                break;
            case ROBOT_SERIAL_COACH_ANTHONY_BIOBUZZ_REPLICA:
                initCoachAnthonyBiobuzzReplicaRobot();
                break;
            case ROBOT_SERIAL_MILLENNIUM_STARTER_BOT:
                initMillenniumStarterRobot();
                break;
            case ROBOT_SERIAL_MILLENNIUM_SWERVE:
                initMillenniumSwerveRobot();
                break;
            default:
                // Unknown robot
                break;
        }

        initialized = true;
    }

    private static void initMillenniumSwerveRobot() {
        robotName = "Millennium Swerve";

        isSwerveChassis = true;
        isMecanumChassis = false;
        // vvv CAD Offsets vvv
//        xPodOffset = -128.0;
//        yPodOffset = -194.5;
        // vvv Manual Measurements vvv
        xPodOffset = -120.0;
        yPodOffset = -190.0;
        xPodDirection = GoBildaPinpointDriver.EncoderDirection.REVERSED;
        yPodDirection = GoBildaPinpointDriver.EncoderDirection.REVERSED;
        foresightConfig = new ForesightConfig(
                c -> {
                    Controller primaryTranslationalForward = Controller.proportional(0.3512807474784043);
                    Controller secondaryTranslationalForward = Controller.proportional(0.12978884979882607);
                    Controller primaryTranslationalLateral = Controller.proportional(0.28005340841741366);
                    Controller secondaryTranslationalLateral = Controller.proportional(0.10347225124534201);

                    c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                    c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                    c.coast.set(Controller.proportionalFeedforward(0.018373975281209678));
                    c.brake.set(Controller.proportionalFeedforward(0.015617878989028226));

                    c.headingFeedback.set(Controller.proportional(6.340526954006981));
                    c.headingBrakeCoefficients.set(Vector2D.cartesian(-0.01972516061629269, 0.06135801526420156));

                    c.linearBrakeCoefficients.set(Matrix.diag(-0.017346803914940593, -0.01595119111181158));
                    c.quadraticBrakeCoefficients.set(Matrix.diag(0.0018287854967594804, 0.003391574566543929));

                    c.maxAchievableForwardVelocity.set(60.57971780717996);
                    c.maxAchievableStrafeVelocity.set(63.480653189551234);
                    c.naturalForwardDeceleration.set(83.1194661688527);
                    c.naturalStrafeDeceleration.set(58.61634081124436);
                }
        );

        leftFrontCoaxialPodConfig = new CoaxialPodConfig(
                c -> {
                    c.name.set("swerveLeftFront");
                    c.motorName.set("lf");
                    c.servoName.set("lfTurn");
                    c.servoEncoderName.set("lfTurnEncoder");
                    c.turnController.set(new SwervePIDFController("lf", 0.35, 0.0, 0.0325, 0.07, 0.03,  0.4));
                    c.driveDirection.set(DcMotorSimple.Direction.FORWARD);
                    c.servoDirection.set(DcMotorSimple.Direction.FORWARD);
                    c.analogMinVoltage.set(0.006);
                    c.analogMaxVoltage.set(3.212);
                    c.podOffset.set(Vector2D.cartesian(1675,1515 ));
                    c.angleOffsetRad.set(Math.toRadians(277.9));
                    c.encoderReversed.set(true);
                }
        );

        rightFrontCoaxialPodConfig = new CoaxialPodConfig(
                c -> {
                    c.name.set("swerveRightFront");
                    c.motorName.set("rf");
                    c.servoName.set("rfTurn");
                    c.servoEncoderName.set("rfTurnEncoder");
                    c.turnController.set(new SwervePIDFController("rf", 0.35, 0.0, 0.0325, 0.08, 0.03, 0.4));
                    c.driveDirection.set(DcMotorSimple.Direction.FORWARD);
                    c.servoDirection.set(DcMotorSimple.Direction.FORWARD);
                    c.analogMinVoltage.set(0.004);
                    c.analogMaxVoltage.set(3.199);
                    c.podOffset.set(Vector2D.cartesian(1675,-1515 ));
                    c.angleOffsetRad.set(Math.toRadians(218.7));
                    c.encoderReversed.set(true);
                }
        );

        leftBackCoaxialPodConfig = new CoaxialPodConfig(
                c -> {
                    c.name.set("swerveLeftBack");
                    c.motorName.set("lb");
                    c.servoName.set("lbTurn");
                    c.servoEncoderName.set("lbTurnEncoder");
                    c.turnController.set(new SwervePIDFController("lb", 0.35, 0.0, 0.0325, 0.11, 0.03, 0.4));
                    c.driveDirection.set(DcMotorSimple.Direction.FORWARD);
                    c.servoDirection.set(DcMotorSimple.Direction.FORWARD);
                    c.analogMinVoltage.set(0.004);
                    c.analogMaxVoltage.set(3.199);
                    c.podOffset.set(Vector2D.cartesian(-1675,1515 ));
                    c.angleOffsetRad.set(Math.toRadians(301.5));
                    c.encoderReversed.set(true);
                }
        );

        rightBackCoaxialPodConfig = new CoaxialPodConfig(
                c -> {
                    c.name.set("swerveRightBack");
                    c.motorName.set("rb");
                    c.servoName.set("rbTurn");
                    c.servoEncoderName.set("rbTurnEncoder");
                    c.turnController.set(new SwervePIDFController("rb", 0.35, 0.0, 0.0325, 0.09, 0.03, 0.4));
                    c.driveDirection.set(DcMotorSimple.Direction.FORWARD);
                    c.servoDirection.set(DcMotorSimple.Direction.FORWARD);
                    c.analogMinVoltage.set(0.002);
                    c.analogMaxVoltage.set(3.219);
                    c.podOffset.set(Vector2D.cartesian(-1675,-1515 ));
                    c.angleOffsetRad.set(Math.toRadians(334.4));
                    c.encoderReversed.set(true);
                }
        );
    }

    private static void initMillenniumStarterRobot() {
        robotName = "Millennium Starter";

        isMecanumChassis = true;
        isSwerveChassis = false;
        xPodOffset = -84.0;
        yPodOffset = -168.0;
        xPodDirection = GoBildaPinpointDriver.EncoderDirection.REVERSED;
        yPodDirection = GoBildaPinpointDriver.EncoderDirection.REVERSED;

        mecanumFrontLeftMotorDirection = DcMotorSimple.Direction.REVERSE;
        mecanumBackLeftMotorDirection = DcMotorSimple.Direction.REVERSE;
        mecanumBackRightMotorDirection = DcMotorSimple.Direction.FORWARD;
        mecanumFrontRightMotorDirection = DcMotorSimple.Direction.FORWARD;

        foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.15054265544715764);
                Controller secondaryTranslationalForward = Controller.proportional(0.0556214886138864);
                Controller primaryTranslationalLateral = Controller.proportional(0.1972822375468673);
                Controller secondaryTranslationalLateral = Controller.proportional(0.07289051529509401);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.016223893876644743));
                c.brake.set(Controller.proportionalFeedforward(0.013790309795148031));

                c.headingFeedback.set(Controller.proportional(2.7109960647229423));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03923918500290919, 0.005238250122071822));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06691777859993613, 0.05651738468443017));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0010499120508739041, 0.001184877917208147));

                c.maxAchievableForwardVelocity.set(63.005591468932366);
                c.maxAchievableStrafeVelocity.set(53.046979792969296);
                c.naturalForwardDeceleration.set(35.00835406004796);
                c.naturalStrafeDeceleration.set(49.609008938604696);
            }
        );
    }

    private static void initCoachAnthonyProgrammingChassisRobot() {
        robotName = "Coach Anthony Prog Chassis";

        isMecanumChassis = true;
        isSwerveChassis = false;
        xPodOffset = -84.0;
        yPodOffset = -168.0;
        xPodDirection = GoBildaPinpointDriver.EncoderDirection.REVERSED;
        yPodDirection = GoBildaPinpointDriver.EncoderDirection.REVERSED;
        mecanumFrontLeftMotorDirection = DcMotorSimple.Direction.REVERSE;
        mecanumBackLeftMotorDirection = DcMotorSimple.Direction.REVERSE;
        mecanumBackRightMotorDirection = DcMotorSimple.Direction.FORWARD;
        mecanumFrontRightMotorDirection = DcMotorSimple.Direction.FORWARD;

        foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.15054265544715764);
                Controller secondaryTranslationalForward = Controller.proportional(0.0556214886138864);
                Controller primaryTranslationalLateral = Controller.proportional(0.1972822375468673);
                Controller secondaryTranslationalLateral = Controller.proportional(0.07289051529509401);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.016223893876644743));
                c.brake.set(Controller.proportionalFeedforward(0.013790309795148031));

                c.headingFeedback.set(Controller.proportional(2.7109960647229423));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03923918500290919, 0.005238250122071822));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06691777859993613, 0.05651738468443017));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0010499120508739041, 0.001184877917208147));

                c.maxAchievableForwardVelocity.set(63.005591468932366);
                c.maxAchievableStrafeVelocity.set(53.046979792969296);
                c.naturalForwardDeceleration.set(35.00835406004796);
                c.naturalStrafeDeceleration.set(49.609008938604696);
            }
        );
    }

    private static void initCoachAnthonyBiobuzzReplicaRobot() {
        robotName = "Coach Anthony BIOBUZZ Replica";

        isMecanumChassis = false;
        isSwerveChassis = true;
        xPodOffset = -128.0;
        yPodOffset = -194.5;
        xPodDirection = GoBildaPinpointDriver.EncoderDirection.REVERSED;
        yPodDirection = GoBildaPinpointDriver.EncoderDirection.REVERSED;
        turretOffsetAngle = -9.1;

        foresightConfig = new ForesightConfig(
                c -> {
                    Controller primaryTranslationalForward = Controller.proportional(0.3512807474784043);
                    Controller secondaryTranslationalForward = Controller.proportional(0.12978884979882607);
                    Controller primaryTranslationalLateral = Controller.proportional(0.28005340841741366);
                    Controller secondaryTranslationalLateral = Controller.proportional(0.10347225124534201);

                    c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                    c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                    c.coast.set(Controller.proportionalFeedforward(0.018373975281209678));
                    c.brake.set(Controller.proportionalFeedforward(0.015617878989028226));

                    c.headingFeedback.set(Controller.proportional(6.340526954006981));
                    c.headingBrakeCoefficients.set(Vector2D.cartesian(-0.01972516061629269, 0.06135801526420156));

                    c.linearBrakeCoefficients.set(Matrix.diag(-0.017346803914940593, -0.01595119111181158));
                    c.quadraticBrakeCoefficients.set(Matrix.diag(0.0018287854967594804, 0.003391574566543929));

                    c.maxAchievableForwardVelocity.set(60.57971780717996);
                    c.maxAchievableStrafeVelocity.set(63.480653189551234);
                    c.naturalForwardDeceleration.set(83.1194661688527);
                    c.naturalStrafeDeceleration.set(58.61634081124436);
                }
        );

        leftFrontCoaxialPodConfig = new CoaxialPodConfig(
                c -> {
                    c.name.set("swerveLeftFront");
                    c.motorName.set("lf");
                    c.servoName.set("lfTurn");
                    c.servoEncoderName.set("lfTurnEncoder");
                    c.turnController.set(new SwervePIDFController("lf", 0.35, 0.0, 0.0325, 0.07, 0.03,  0.4));
                    c.driveDirection.set(DcMotorSimple.Direction.REVERSE);
                    c.servoDirection.set(DcMotorSimple.Direction.FORWARD);
                    c.analogMinVoltage.set(0.003);
                    c.analogMaxVoltage.set(3.183);
                    c.podOffset.set(Vector2D.cartesian(1675,1515 ));
                    c.angleOffsetRad.set(Math.toRadians(75.8));
                    c.encoderReversed.set(true);
                }
        );

        rightFrontCoaxialPodConfig = new CoaxialPodConfig(
                c -> {
                    c.name.set("swerveRightFront");
                    c.motorName.set("rf");
                    c.servoName.set("rfTurn");
                    c.servoEncoderName.set("rfTurnEncoder");
                    c.turnController.set(new SwervePIDFController("rf", 0.35, 0.0, 0.0325, 0.08, 0.03, 0.4));
                    c.driveDirection.set(DcMotorSimple.Direction.REVERSE);
                    c.servoDirection.set(DcMotorSimple.Direction.FORWARD);
                    c.analogMinVoltage.set(0.006);
                    c.analogMaxVoltage.set(3.163);
                    c.podOffset.set(Vector2D.cartesian(1675,-1515 ));
                    c.angleOffsetRad.set(Math.toRadians(176.2));
                    c.encoderReversed.set(true);
                }
        );

        leftBackCoaxialPodConfig = new CoaxialPodConfig(
                c -> {
                    c.name.set("swerveLeftBack");
                    c.motorName.set("lb");
                    c.servoName.set("lbTurn");
                    c.servoEncoderName.set("lbTurnEncoder");
                    c.turnController.set(new SwervePIDFController("lb", 0.35, 0.0, 0.0325, 0.11, 0.03, 0.4));
                    c.driveDirection.set(DcMotorSimple.Direction.REVERSE);
                    c.servoDirection.set(DcMotorSimple.Direction.FORWARD);
                    c.analogMinVoltage.set(0.006);
                    c.analogMaxVoltage.set(3.191);
                    c.podOffset.set(Vector2D.cartesian(-1675,1515 ));
                    c.angleOffsetRad.set(Math.toRadians(348.5));
                    c.encoderReversed.set(true);
                }
        );

        rightBackCoaxialPodConfig = new CoaxialPodConfig(
                c -> {
                    c.name.set("swerveRightBack");
                    c.motorName.set("rb");
                    c.servoName.set("rbTurn");
                    c.servoEncoderName.set("rbTurnEncoder");
                    c.turnController.set(new SwervePIDFController("rb", 0.35, 0.0, 0.0325, 0.09, 0.03, 0.4));
                    c.driveDirection.set(DcMotorSimple.Direction.REVERSE);
                    c.servoDirection.set(DcMotorSimple.Direction.FORWARD);
                    c.analogMinVoltage.set(0.002);
                    c.analogMaxVoltage.set(3.189);
                    c.podOffset.set(Vector2D.cartesian(-1675,-1515 ));
                    c.angleOffsetRad.set(Math.toRadians(314.2));
                    c.encoderReversed.set(true);
                }
        );

        scrabblerRetractPosition = 80;
        scrabblerExtendPosition = 243;
        hasNewLauncher = true;
    }

    public static boolean isSwerveChassis() {
        init();

        return isSwerveChassis;
    }

    public static boolean isMecanumChassis() {
        init();

        return isMecanumChassis;
    }

    public static  ForesightConfig getForesightConfig() {
        init();

        return foresightConfig;
    }

    public static CoaxialPodConfig getLeftFrontCoaxialPodConfig() {
        init();

        return leftFrontCoaxialPodConfig;
    }

    public static CoaxialPodConfig getLeftBackCoaxialPodConfig() {
        init();

        return leftBackCoaxialPodConfig;
    }

    public static CoaxialPodConfig getRightBackCoaxialPodConfig() {
        init();

        return rightBackCoaxialPodConfig;
    }

    public static CoaxialPodConfig getRightFrontCoaxialPodConfig() {
        init();

        return rightFrontCoaxialPodConfig;
    }

    public static double getXPodOffset() {
        init();

        return xPodOffset;
    }

    public static double getYPodOffset() {
        init();

        return yPodOffset;
    }

    public static GoBildaPinpointDriver.EncoderDirection getXPodDirection() {
        init();

        return xPodDirection;
    }

    public static GoBildaPinpointDriver.EncoderDirection getYPodDirection() {
        init();

        return yPodDirection;
    }

    public static DcMotorSimple.Direction getMecanumFrontLeftMotorDirection() {
        init();

        return mecanumFrontLeftMotorDirection;
    }

    public static DcMotorSimple.Direction getMecanumBackLeftMotorDirection() {
        init();

        return mecanumBackLeftMotorDirection;
    }
    public static DcMotorSimple.Direction getMecanumBackRightMotorDirection() {
        init();

        return mecanumBackRightMotorDirection;
    }
    public static DcMotorSimple.Direction getMecanumFrontRightMotorDirection() {
        init();

        return mecanumFrontRightMotorDirection;
    }

    public static double getScrabblerRetractPosition() {
        init();

        return scrabblerRetractPosition;
    }

    public static double getScrabblerExtendPosition() {
        init();

        return scrabblerExtendPosition;
    }

    public static double getScrabblerZeroPosition() {
        init();

        return scrabblerZeroPosition;
    }

    public static double getTurretOffsetAngle() {
        init();

        return turretOffsetAngle;
    }

    public static boolean hasNewLauncher() {
        init();

        return hasNewLauncher;
    }
}
