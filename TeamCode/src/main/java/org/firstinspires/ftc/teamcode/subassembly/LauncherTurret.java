package org.firstinspires.ftc.teamcode.subassembly;

import org.firstinspires.ftc.robotcore.external.Telemetry;


public interface LauncherTurret {
    void init();

    void loop();

    boolean isInitialized();

    void setTurretAngle(double angle);
    int getMotorRpm();
    void setLauncherRpm(int rpm);
    int getLauncherRpm();
    boolean isLauncherRunning();

    void toggleLauncher ();

    void startLauncher();

    void stopLauncher();


    void outputTelemetry(Telemetry telemetry);
}
