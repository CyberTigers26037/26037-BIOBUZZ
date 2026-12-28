package org.firstinspires.ftc.teamcode.subassembly;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.DebugConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;


public class TurretSystem {

    private final LauncherTurret launcherTurret;
    private final Command startLauncherCommand;
    private final Command stopLauncherCommand;
    private final Command waitForLauncherInitCommand;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double turretAngle = 90;

    public TurretSystem (HardwareMap hardwareMap) {
        if (RobotConfig.hasNewLauncher()) {
            launcherTurret = new LauncherTurretWithOverdrive(hardwareMap, true);
        }
        else {
            launcherTurret = new LauncherTurretWithLimitSwitch(hardwareMap, true);
        }
        startLauncherCommand = instant(this::startLauncher);
        stopLauncherCommand = instant(this::stopLauncher);
        waitForLauncherInitCommand = Command.build()
                .setDone(launcherTurret::isInitialized);
    }

    public void loop (double joystickAmount) {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        if (Math.abs(joystickAmount) > 0.01) {
            turretAngle += joystickAmount * 90 * dt;
            turretAngle = Range.clip(turretAngle, 0, 180);
        }
        launcherTurret.setTurretAngle(turretAngle);
        launcherTurret.loop();
        if (isLauncherRunning()) {
            if (isPollenLauncherAtTargetRpm()) {
                NumberPlateLightingSystem.getInstance().overrideNumberPlateColor(NumberPlateLightingSystem.LightColor.GREEN);
            }
            else {
                NumberPlateLightingSystem.getInstance().overrideNumberPlateColor(NumberPlateLightingSystem.LightColor.YELLOW);
            }
        }
        else {
            NumberPlateLightingSystem.getInstance().stopOverridingNumberPlateColor();
        }
    }


    public int getMotorRpm(){
        return launcherTurret.getMotorRpm();
    }

    public void toggleLauncher() {
        launcherTurret.toggleLauncher();
    }
    public boolean isLauncherRunning() {
        return launcherTurret.isLauncherRunning();
    }

    public void startLauncher() {
        launcherTurret.startLauncher();
    }

    public void stopLauncher() {
        launcherTurret.stopLauncher();
    }

    public void adjustLauncherRpm(int amount) {
        int currpm = launcherTurret.getLauncherRpm();
        launcherTurret.setLauncherRpm(currpm + amount);
    }

    public void setLauncherRpm(int rpm) {
        launcherTurret.setLauncherRpm(rpm);
    }

    public void outputTelemetry(Telemetry telemetry) {
        if(DebugConfig.isDebugEnabled()) {
            telemetry.addData("turretangle", turretAngle);
        }
        launcherTurret.outputTelemetry(telemetry);
    }

    public void setAngle(double angle) {
        turretAngle = Range.clip(angle, 0, 180);

    }

    public void adjustRpmForDistance(double distanceToTarget) {
        int newRpm = 3800;

        if (distanceToTarget > 60) {
            // need to do testing to replace these numbers.
            newRpm = 3800;
        } else if(distanceToTarget > 50) {
            newRpm = 3800;
        }
        launcherTurret.setLauncherRpm(newRpm);
    }
    public boolean isPollenLauncherAtTargetRpm(){
        return (Math.abs(launcherTurret.getLauncherRpm() - launcherTurret.getMotorRpm()) < 300);
    }

    public Command getStartLauncherCommand() {
        return startLauncherCommand;
    }

    public Command getStopLauncherCommand() {
        return stopLauncherCommand;
    }

    public Command getWaitForLauncherInitCommand() {
        return waitForLauncherInitCommand;
    }
}
