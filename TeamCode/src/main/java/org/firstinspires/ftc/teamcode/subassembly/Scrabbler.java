package org.firstinspires.ftc.teamcode.subassembly;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.robot.Robot;
import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.servos.AxonServo;

public class Scrabbler {
    private static final int UP_ANGLE = RobotConfig.getScrabblerUpAngle();
    private static final int DOWN_ANGLE = RobotConfig.getScrabblerDownAngle();
    private static final int ZERO_ANGLE = RobotConfig.getScrabblerZeroAngle();
    private final AxonServo servo;
    private final Command lowerCommand;
    private final Command raiseCommand;
    private boolean isRunning;

    public Scrabbler(HardwareMap hardwareMap) {
        Servo servo = hardwareMap.get(Servo.class, "scrabbler");
        this.servo = new AxonServo(servo, null, false);
        lowerCommand = instant(this::lower);
        raiseCommand = instant(this::raise);
    }

    public void zero() {
        servo.setTargetAngle(ZERO_ANGLE);
    }

    public void raise() {
        servo.setTargetAngle(UP_ANGLE);
        isRunning = false;
    }

    public void lower() {
        servo.setTargetAngle(DOWN_ANGLE);
        isRunning = true;
    }

    public void adjustAngle(double amount) {
        servo.adjustTargetAngle(amount);
    }

    public double getAngle() {
        return servo.getTargetAngle();
    }
    public Command getLowerCommand(){
        return lowerCommand;
    }
    public Command getRaiseCommand(){
        return raiseCommand;
    }

    public boolean isRunning() {
        return isRunning;
    }
}


