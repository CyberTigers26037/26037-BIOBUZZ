package org.firstinspires.ftc.teamcode.config;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Device;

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

    private static int scrabblerUpAngle = 84;
    private static int scrabblerDownAngle = 247;
    private static int scrabblerZeroAngle = 180; // DO NOT CHANGE
    private static double turretOffsetAngle = -1.8;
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

        isMecanumChassis = true;
        isSwerveChassis = false;
        xPodOffset = -130.0;
        yPodOffset = -190.0;
        xPodDirection = GoBildaPinpointDriver.EncoderDirection.REVERSED;
        yPodDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;

        mecanumFrontLeftMotorDirection = DcMotorSimple.Direction.FORWARD;
        mecanumBackLeftMotorDirection = DcMotorSimple.Direction.FORWARD;
        mecanumBackRightMotorDirection = DcMotorSimple.Direction.REVERSE;
        mecanumFrontRightMotorDirection = DcMotorSimple.Direction.REVERSE;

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

        scrabblerUpAngle = 80;
        scrabblerDownAngle = 243;
        hasNewLauncher = false;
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

    public static int getScrabblerUpAngle() {
        init();

        return scrabblerUpAngle;
    }

    public static int getScrabblerDownAngle() {
        init();

        return scrabblerDownAngle;
    }

    public static int getScrabblerZeroAngle() {
        init();

        return scrabblerZeroAngle;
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
