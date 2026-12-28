package org.firstinspires.ftc.teamcode.subassembly;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.ServoControllerEx;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
public class Scrabbler {
    private static final double RETRACT_POSITION = RobotConfig.getScrabblerRetractPosition();
    private static final double EXTEND_POSITION = RobotConfig.getScrabblerExtendPosition();
    private static final double ZERO_POSITION = RobotConfig.getScrabblerZeroPosition();
    private static final double MIN_PWM = 850;
    private static final double MAX_PWM = 2088;
    private final Servo frontServo;
    private final Servo backServo;

    private final Command extendCommand;
    private final Command retractCommand;
    private boolean isRunning;

    public Scrabbler(HardwareMap hardwareMap) {
        frontServo = hardwareMap.get(Servo.class, "frontScrabbler");
        backServo = hardwareMap.get(Servo.class, "backScrabbler");
        setServoRange(frontServo);
        setServoRange(backServo);
        extendCommand = instant(this::extend);
        retractCommand = instant(this::retract);
    }
    private void setServoRange(Servo servo) {
        if(servo.getController() instanceof ServoControllerEx) {
            ServoControllerEx controller = (ServoControllerEx) servo.getController();
            controller.setServoPwmRange(
                    servo.getPortNumber(),
                    new PwmControl.PwmRange(MIN_PWM, MAX_PWM)
            );
        }
    }

    public void zero() {
        frontServo.setPosition(ZERO_POSITION);
        backServo.setPosition(ZERO_POSITION);
    }

    public void retract() {
        frontServo.setPosition(RETRACT_POSITION);
        backServo.setPosition(RETRACT_POSITION);
        isRunning = false;
    }

    public void extend() {
        frontServo.setPosition(EXTEND_POSITION);
        backServo.setPosition(EXTEND_POSITION);
        isRunning = true;
    }

    public void adjustPosition(double amount) {
        double newPosition = frontServo.getPosition() + amount;
        frontServo.setPosition(newPosition);
        backServo.setPosition(newPosition);
    }

    public double getPosition() {
        return frontServo.getPosition();
    }
    public Command getExtendCommand(){
        return extendCommand;
    }
    public Command getRetractCommand(){
        return retractCommand;
    }

    public boolean isRunning() {
        return isRunning;
    }
}


