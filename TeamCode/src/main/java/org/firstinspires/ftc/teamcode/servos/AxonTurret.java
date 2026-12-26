package org.firstinspires.ftc.teamcode.servos;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.util.Range;

public class AxonTurret {
    private final Servo servo;
    private static final double MIN_PWM = 500;
    private static final double MAX_PWM = 2500;
    private static final double TURRET_RANGE_DEGREES = 350.0 * 3.2 / 2.75; // 407 per GoBilda
    private static final double TURRET_MIN_DEGREES = - TURRET_RANGE_DEGREES / 2;
    private static final double TURRET_MAX_DEGREES = TURRET_RANGE_DEGREES / 2;

    public AxonTurret(Servo servo) {
        this.servo = servo;
        this.servo.setDirection(Servo.Direction.REVERSE);
        setServoRange();
    }

    private void setServoRange() {
        if(servo.getController() instanceof ServoControllerEx) {
            ServoControllerEx controller = (ServoControllerEx) servo.getController();
            controller.setServoPwmRange(
                    servo.getPortNumber(),
                    new PwmControl.PwmRange(MIN_PWM, MAX_PWM)
            );
        }
    }

    public void setAngle(double angle) {
        servo.setPosition(angleToServoPosition(angle));
    }

    public void adjustAngle(double adjustmentInDegrees) {
        double angle = getAngle() + adjustmentInDegrees;
        servo.setPosition(angleToServoPosition(angle));
    }

    public double getAngle() {
        return servoPositionToAngle(servo.getPosition());
    }

    private static double angleToServoPosition(double angleDegrees) {
        return Range.scale(angleDegrees, TURRET_MIN_DEGREES, TURRET_MAX_DEGREES, 0, 1);
    }

    private static double servoPositionToAngle(double servoPosition) {
        return Range.scale(servoPosition, 0, 1, TURRET_MIN_DEGREES, TURRET_MAX_DEGREES);
    }
}
