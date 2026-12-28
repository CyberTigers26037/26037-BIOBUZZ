package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subassembly.Scrabbler;
@SuppressWarnings("unused")
@TeleOp
public class ScrabblerTestOpMode extends OpMode {
    private Scrabbler scrabbler;

    @Override
    public void init() {
        scrabbler = new Scrabbler(hardwareMap);
        scrabbler.zero();
    }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed()) {
            scrabbler.extend();
        }

        if (gamepad1.bWasPressed()) {
            scrabbler.retract();
        }

        if (gamepad1.dpadUpWasPressed()) {
            scrabbler.adjustPosition(+ 0.01);
        }

        if (gamepad1.dpadDownWasPressed()) {
            scrabbler.adjustPosition(- 0.01);
        }
        telemetry.addData("position", scrabbler.getPosition());
    }
}
