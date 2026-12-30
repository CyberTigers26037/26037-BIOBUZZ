package org.firstinspires.ftc.teamcode.subassembly;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.DebugConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.servos.RTPAxon;

public class Scrabbler {
    private static final double RETRACT_POSITION = RobotConfig.getScrabblerRetractPosition();
    private static final double EXTEND_POSITION = RobotConfig.getScrabblerExtendPosition();
    private static final double ZERO_POSITION = RobotConfig.getScrabblerZeroPosition();
    private static final double MIN_PWM = 850;
    private static final double MAX_PWM = 2088;
    private final RTPAxon scrabblerServo;
   // private final Servo backServo;

    private final Command extendCommand;
    private final Command retractCommand;
    private boolean isRunning;

    public Scrabbler(HardwareMap hardwareMap) {
        CRServo crServo = hardwareMap.get(CRServo.class, "scrabblerServo");
        AnalogInput encoder = hardwareMap.get(AnalogInput.class, "scrabblerEncoder");
        scrabblerServo = new RTPAxon(crServo, encoder, 0.0 ,false, "scrabbler");
        scrabblerServo.setPidCoeffs(0.007, 0.00041, 0.0002);
        scrabblerServo.resetHomeAngle();
        extendCommand = instant(this::extend);
        retractCommand = instant(this::retract);
    }
    public void update() {
        scrabblerServo.update();
    }


    public void zero() {
       // scrabblerServo.setPosition(ZERO_POSITION);
        scrabblerServo.setTargetRotation(ZERO_POSITION);
    }

    public void retract() {
       // scrabblerServo.setPosition(RETRACT_POSITION);
        scrabblerServo.setTargetRotation(ZERO_POSITION);
        isRunning = false;
    }

    public void extend() {
       // scrabblerServo.setPosition(EXTEND_POSITION);
        scrabblerServo.setTargetRotation(EXTEND_POSITION);

        isRunning = true;
    }

    public void adjustPosition(double amount) {
       // double newPosition = scrabblerServo.getPosition() + amount;
      //  scrabblerServo.setPosition(newPosition);
          double newPosition = scrabblerServo.getTargetRotation() + amount;
         // scrabblerServo.setTargetRotation(Range.clip(newPosition, ZERO_POSITION,EXTEND_POSITION));
          scrabblerServo.setTargetRotation(newPosition);

    }
    public void outputTelemetry(Telemetry telemetry) {
        telemetry.addLine(scrabblerServo.log());
    }

    public double getPosition() {
       // return scrabblerServo.getPosition();
        return scrabblerServo.getTargetRotation();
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


