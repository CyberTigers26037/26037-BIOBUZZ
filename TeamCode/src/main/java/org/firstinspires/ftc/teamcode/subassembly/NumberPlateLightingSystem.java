package org.firstinspires.ftc.teamcode.subassembly;

import android.content.Context;

import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;

@SuppressWarnings("unused")
public class NumberPlateLightingSystem implements OpModeManagerNotifier.Notifications {
    public enum LightColor{
        NONE,
        RED,
        BLUE,
        GREEN,
        YELLOW
    }
    private static NumberPlateLightingSystem instance;

    private static final double OFF = 0.0;
    private static final double BLUE = 0.611;
    private static final double RED = 0.279;
    private static final double GREEN = 0.500;
    private static final double YELLOW = 0.388;

//    private boolean initialized;
    private Servo rgbLight;
    private LightColor numberPlateColor;
    private LightColor currentLightColor = LightColor.NONE;

    @OnCreateEventLoop
    public static void attachEventLoop(Context context, FtcEventLoop eventLoop) {
        OpModeManagerImpl opModeManager = eventLoop.getOpModeManager();
        opModeManager.registerListener(NumberPlateLightingSystem.getInstance());
    }

    public static NumberPlateLightingSystem getInstance() {
        if (instance == null) {
            instance = new NumberPlateLightingSystem();
        }

        return instance;
    }

    @Override
    public void onOpModePreInit(OpMode opMode) {
        rgbLight = opMode.hardwareMap.tryGet(Servo.class, "light");
        NumberPlateSensor numberPlateSensor = new NumberPlateSensor(opMode.hardwareMap);

        if (rgbLight == null) {
            opMode.telemetry.addLine("Unable to init lighting system, cannot find allianceLight");
            return;
        }

        if (!numberPlateSensor.isPresent()) {
            opMode.telemetry.addLine("Unable to init lighting system, cannot find Number Plate Sensor");
            return;
        }

//        initialized = true;
        numberPlateColor = numberPlateSensor.isNumberPlateBlue() ? LightColor.BLUE: LightColor.RED;


        setLightColor(numberPlateColor, true);
    }

    private void setLightColor(LightColor lightColor, boolean force) {
        if ((!force) && (lightColor == currentLightColor)) return;

        if (lightColor == LightColor.BLUE) {
            rgbLight.setPosition(BLUE);
        }
        else if(lightColor == LightColor.RED){
            rgbLight.setPosition(RED);
        }
        else if(lightColor == LightColor.GREEN){
            rgbLight.setPosition(GREEN);
        }
        else if(lightColor == LightColor.YELLOW){
            rgbLight.setPosition(YELLOW);
        }
        currentLightColor = lightColor;
    }


    public void overrideNumberPlateColor(LightColor lightColor) {
        setLightColor(lightColor, false);
    }
    public void stopOverridingNumberPlateColor() {
        setLightColor(numberPlateColor, false);
    }

    @Override
    public void onOpModePreStart(OpMode opMode) {
//        if (!initialized) return;

//        rgbLight.setPosition(OFF);
    }

    @Override
    public void onOpModePostStop(OpMode opMode) {
//        if (!initialized) return;

//        rgbLight.setPosition(OFF);
    }
}