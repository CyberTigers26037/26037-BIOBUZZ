package org.firstinspires.ftc.teamcode.subassembly;


import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;



public class ArtifactLauncher {
    private final DcMotorEx flywheelMotor;
    private int flywheelRpm = 3500;
    public boolean isRunning;
    private static final int MIN_RPM =  2000;
    private static final int MAX_RPM = 4500;
    private static final double MOTOR_TICKS_PER_REVOLUTION = 28;
    private static final double SECONDS_PER_MINUTE = 60;

    public int getFlywheelRpm(){
        return flywheelRpm;
    }

    public void adjustFlywheelRpm(int amount){
        flywheelRpm = Range.clip(amount, MIN_RPM, MAX_RPM);
        flywheelMotor.setVelocity(rpmToTps(flywheelRpm));
    }


    public ArtifactLauncher(HardwareMap hwMap, String devicename, boolean isMotorReversed) {
        flywheelMotor = hwMap.get(DcMotorEx.class, devicename);
        if (isMotorReversed) {
            flywheelMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        }
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setVelocityPIDFCoefficients(10, 3, 0, 0);
        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

    }

    private double rpmToTps(int rpm) {
        // Converts revolutions per minute (RPM) to ticks per second (TPS)
        return rpm * MOTOR_TICKS_PER_REVOLUTION / SECONDS_PER_MINUTE;
    }

    private int tpsToRpm(double tps) {
        // Converts ticks per second (TPS) to revolutions per minute (RPM)
        return (int)(tps / MOTOR_TICKS_PER_REVOLUTION * SECONDS_PER_MINUTE);
    }

    public void startFlywheelMotor() {
        flywheelMotor.setVelocity(rpmToTps(flywheelRpm));
        isRunning = true;
    }

    public void stopFlywheelMotor() {
        flywheelMotor.setVelocity(0);
        isRunning = false;
    }

    public int getMotorRpm() {
        return tpsToRpm(flywheelMotor.getVelocity());
    }


    public boolean isRunning(){
        return isRunning;
    }

    public void setFlywheelRpm(int rpm) {
        if (flywheelRpm == rpm) {
            return;
        }

        flywheelRpm = rpm;
        flywheelRpm = Range.clip(flywheelRpm, MIN_RPM, MAX_RPM);
        if (isRunning) {
            flywheelMotor.setVelocity(rpmToTps(flywheelRpm));
        }
    }






    public boolean isLauncherAboveMinSpeed() {
        return getMotorRpm() > MIN_RPM;
    }
}

