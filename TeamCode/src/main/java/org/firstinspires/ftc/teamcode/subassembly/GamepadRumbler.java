package org.firstinspires.ftc.teamcode.subassembly;

import com.qualcomm.robotcore.hardware.Gamepad;

public class GamepadRumbler {
    Gamepad.RumbleEffect timeToParkEffect = new Gamepad.RumbleEffect.Builder()
                .addStep(0.0, 1.0, 500)  //  Rumble right motor 100% for 500 mSec
                .addStep(0.0, 0.0, 300)  //  Pause for 300 mSec
                .addStep(1.0, 0.0, 250)  //  Rumble left motor 100% for 250 mSec
                .addStep(0.0, 0.0, 250)  //  Pause for 250 mSec
                .addStep(1.0, 0.0, 250)  //  Rumble left motor 100% for 250 mSec
                .build();

    public void launcherOn(Gamepad gamepad) {
        gamepad.rumble(0.9, 0.9, 100);  // 200 mSec burst on left motor.

    }
    public void timeToPark(Gamepad gamepad) {
        gamepad.runRumbleEffect(timeToParkEffect);
    }
}
