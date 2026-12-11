package org.firstinspires.ftc.teamcode.subassembly;

import com.qualcomm.robotcore.hardware.Gamepad;

public class GamepadRumbler {
    Gamepad.RumbleEffect timeToParkEffect = new Gamepad.RumbleEffect.Builder()
                .addStep(3.0, 0.0, 250)  //  Rumble right motor 100% for 500 mSec
                .addStep(0.0, 3.0, 250)  //  Pause for 300 mSec
                .addStep(3.0, 0.0, 250)  //  Rumble left motor 100% for 250 mSec
                .addStep(0.0, 3.0, 250)  //  Pause for 250 mSec
                .addStep(3.0, 0.0, 250)  //  Rumble left motor 100% for 250 mSec
                .addStep(0.0, 3.0, 250)
                .addStep(3.0, 0.0, 250)
                .addStep(0.0, 3.0, 250)
                .build();

    public void launcherOn(Gamepad gamepad) {
        gamepad.rumble(0.2, 0.2, -1);  // 200 mSec burst on left motor.

    }
    public void launcherOff(Gamepad gamepad) {
        gamepad.stopRumble();
    }
    public void timeToPark(Gamepad gamepad) {
        gamepad.runRumbleEffect(timeToParkEffect);
    }
}
