package org.firstinspires.ftc.teamcode.subassembly;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.DebugConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.servos.RTPAxon;

@SuppressWarnings("unused")
public class LauncherTurretWithLimitSwitch implements LauncherTurret {
    // Device Config Constants
    private static final double SERVO_DEG_PER_TURRET_DEG = 2.75;
    private boolean isError = false;

    private final DigitalChannel limitSwitch;
    private boolean initialized;
    private final RTPAxon turretServo;
    private final ArtifactLauncher launcher;

    public LauncherTurretWithLimitSwitch(HardwareMap hardwareMap, boolean isMotorReversed) {
        limitSwitch = hardwareMap.get(DigitalChannel.class, "turretSwitch");
        limitSwitch.setMode(DigitalChannel.Mode.INPUT);
        CRServo servo = hardwareMap.get(CRServo.class, "turretServo");
        AnalogInput encoder = hardwareMap.get(AnalogInput.class, "turretEncoder");

        turretServo = new RTPAxon(servo, encoder, 0, false, "");
        turretServo.setMaxPower(1.0);
        turretServo.setPidCoeffs(0.007, 0.00041, 0.0002);
        launcher = new ArtifactLauncher(hardwareMap,"flywheelMotor", isMotorReversed);
        init();
    }
    public void init(){
        if (limitSwitch.getState()) {
            isError = true;
        }
    }

    public void loop() {
        if (isError){ return;} //refused to operate if an error
        if (!initialized) {
            turretServo.setPower(-0.1);
            turretServo.trackAngle();

            if (limitSwitch.getState()) {
                turretServo.setPower(0);
                turretServo.resetHomeAngle();
                initialized = true;
            }
            return;
        }
        turretServo.update();
    }

    public boolean isInitialized() {
        return initialized;
    }

    public synchronized void rehome() {
        initialized = false;
        turretServo.setPower(0);
    }
    public void setTurretAngle(double angle) {
        if (!initialized) return;

        angle += RobotConfig.getTurretOffsetAngle();

        turretServo.setTargetRotation(angle * SERVO_DEG_PER_TURRET_DEG);
    }
    public int getMotorRpm() {
        return launcher.getMotorRpm();
    }
    public void setLauncherRpm (int rpm){
        launcher.setFlywheelRpm(rpm);
    }
    public void adjustLauncherRpm (int rpm){
        launcher.adjustFlywheelRpm(rpm);
    }
    public int getLauncherRpm(){
        return launcher.getFlywheelRpm();
    }
    public boolean isLauncherRunning(){
        return launcher.isRunning;
    }

    public void toggleLauncher () {
        if (launcher.isRunning()) {
            launcher.stopFlywheelMotor();
        } else {
            launcher.startFlywheelMotor();
        }
       // launcher.setFlywheelRpm(3000);
    }

    public void startLauncher() {
        launcher.startFlywheelMotor();
    }

    public void stopLauncher() {
        launcher.stopFlywheelMotor();
    }


    public void outputTelemetry(Telemetry telemetry) {
        if (isError){
            telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
            telemetry.addData("WARNING TURRET", "<h1><font color ='red'>TURRET LIMIT SWITCH PRESSED</font></h1>");
        }
        if (DebugConfig.isDebugEnabled()) {
            telemetry.addData("limitSwitch", limitSwitch.getState());
            telemetry.addData("isInitialized", isInitialized());
        }
        telemetry.addData("turretRpm", launcher.getFlywheelRpm());
        telemetry.addData("actualTurretRpm", launcher.getMotorRpm());
        telemetry.addLine(turretServo.log());
    }
}
