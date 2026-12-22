package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.servos.AxonServo;

public class launcherTurretServoTuningOpMode extends OpMode{
    private AxonServo axonServo;

    @Override
    public void init() {
       Servo servo = hardwareMap.get(Servo.class, "turretServo");
       axonServo = new AxonServo(servo,null, false);
       axonServo.setTargetAngle(180);
    }

    @Override
    public void loop() {
        axonServo.adjustTargetAngle(gamepad1.right_stick_x);
        telemetry.addData("servoAngle",axonServo.getTargetAngle());
    }
}
