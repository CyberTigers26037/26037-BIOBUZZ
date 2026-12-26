package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.servos.AxonTurret;

@SuppressWarnings("unused")
@TeleOp
public class LauncherTurretServoTuningOpMode extends OpMode{
    private AxonTurret axonTurret;

    @Override
    public void init() {
        Servo servo = hardwareMap.get(Servo.class, "turretServo");
        axonTurret = new AxonTurret(servo);
        axonTurret.setAngle(0);
    }

    @Override
    public void loop() {
        axonTurret.adjustAngle(gamepad1.right_stick_x);
        telemetry.addData("servoAngle",axonTurret.getAngle());
    }
}
