package org.firstinspires.ftc.teamcode.subassembly;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.servos.AxonServo;

public class LauncherTurretWithOverdrive implements LauncherTurret {
    // Device Config Constants
    private static final double SERVO_DEG_PER_TURRET_DEG = 2.75 / 3.2;


    private final AxonServo turretServo;
    private final ArtifactLauncher launcher;

    public LauncherTurretWithOverdrive(HardwareMap hardwareMap, boolean isMotorReversed) {
        Servo servo = hardwareMap.get(Servo.class, "turretServo");

        turretServo = new AxonServo(servo, null,  false);
        launcher = new ArtifactLauncher(hardwareMap, "flywheelMotor", isMotorReversed);
        init();
    }

    public void init() {
    }

    public void loop() {
    }

    public boolean isInitialized() {
        return true;
    }


    public void setTurretAngle(double angle) {

        angle += RobotConfig.getTurretOffsetAngle();

        turretServo.setTargetAngle(angle * SERVO_DEG_PER_TURRET_DEG);
    }

    public int getMotorRpm() {
        return launcher.getMotorRpm();
    }

    public void setLauncherRpm(int rpm) {
        launcher.setFlywheelRpm(rpm);
    }

    public void adjustLauncherRpm(int rpm) {
        launcher.adjustFlywheelRpm(rpm);
    }

    public int getLauncherRpm() {
        return launcher.getFlywheelRpm();
    }

    public boolean isLauncherRunning() {
        return launcher.isRunning;
    }

    public void toggleLauncher() {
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
        telemetry.addData("turretRpm", launcher.getFlywheelRpm());
        telemetry.addData("actualTurretRpm", launcher.getMotorRpm());
    }
}