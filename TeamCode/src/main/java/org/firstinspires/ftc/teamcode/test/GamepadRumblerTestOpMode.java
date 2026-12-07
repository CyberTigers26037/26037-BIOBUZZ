package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.subassembly.GamepadRumbler;
import org.firstinspires.ftc.teamcode.util.Timer;

@TeleOp
public class GamepadRumblerTestOpMode extends OpMode {
    private Timer opmodeTimer = new Timer (10);
    private GamepadRumbler gamepadRumbler;
    @Override
    public void init() {
        gamepadRumbler = new GamepadRumbler();

    }

    @Override
    public void loop() {
        if (gamepad2.leftBumperWasPressed() || gamepad2.rightBumperWasPressed()) {
            gamepadRumbler.launcherOn(gamepad2);

        }
        if (opmodeTimer.isExpired()) {
            gamepadRumbler.timeToPark(gamepad2);
            gamepadRumbler.timeToPark(gamepad1);
            opmodeTimer.stop();
        }
    }
    @Override
    public void start() {
        opmodeTimer.start();
    }
}

