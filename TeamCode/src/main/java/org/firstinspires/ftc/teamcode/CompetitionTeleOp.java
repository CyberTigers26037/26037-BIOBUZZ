package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subassembly.GamepadRumbler;
import org.firstinspires.ftc.teamcode.subassembly.HiveTargeting;
import org.firstinspires.ftc.teamcode.subassembly.Intake;
import org.firstinspires.ftc.teamcode.subassembly.NumberPlateSensor;
import org.firstinspires.ftc.teamcode.subassembly.Scrabbler;
import org.firstinspires.ftc.teamcode.subassembly.TransferSystem;
import org.firstinspires.ftc.teamcode.subassembly.TurretSystem;
import org.firstinspires.ftc.teamcode.util.Timer;

import java.util.List;

@SuppressWarnings("unused")
@TeleOp(name = "CompetitionTeleOp",group="AAA")
//Every update to this code add an Extra A to the group name.
public class CompetitionTeleOp extends OpMode {
     /*
      Control hub
        Motors
            Port 0 : lf (GoBILDA 5202/3/4 series)
            Port 1 : lb (GoBILDA 5202/3/4 series)
            Port 2 : rb (GoBILDA 5202/3/4 series)
            Port 3 : rf (GoBILDA 5202/3/4 series)
        Servos
            Port 0 : lfTurn (Continuous Rotation Servo)
            Port 1 : lbTurn (Continuous Rotation Servo)
            Port 2 : rbTurn (Continuous Rotation Servo)
            Port 2 : rfTurn (Continuous Rotation Servo)
        Analog input Devise
            Port 0 : lfTurnEncoder (Analog input)
            Port 1 : lbTurnEncoder (Analog input)
            Port 2 : rbTurnEncoder (Analog input)
            Port 3 : rfTurnEncoder (Analog input)
        I2C
            Port 0 : imu
            port 1 : pinpoint (goBUILDA pinpoint Odomitry Computer)

    Expansion hub
        Motors
            Port 0 : flywheelMotorPollen (GoBILDA 5202/3/4 series)
            Port 1 : flywheelMotorNectar (GoBILDA 5202/3/4 series)
            Port 2 : intakeMotor (GoBILDA 5202/3/4 series)
            Port 3 : pollenTransferMotor (GoBILDA 5202/3/4 series)
        Servos
            Port 0 : turretServoPollen (Continuous Rotation Servo)
            Port 1 : turretServoNectar (Continuous Rotation Servo)
            Port 2 : light (Servo)
        Digital Devices
            Port 0 : turretSwitchNectar (Digital Device)
            Port 1 : turretSwitchPollen (Digital Device)
            Port 2 : numberPlatesensor (REV Touch Sensor)
        Analog input Devise
            Port 0 : turretEncodeePollen (Analog input)
            Port 1 : turretEncoderNectar (Analog input)
     */

    private ElapsedTime loopTimer;
    private long loopCount;

    private Scrabbler scrabbler;
    private Intake intake;
    private Follower follower;
    private TurretSystem turretSystem;

    private HiveTargeting hiveTargeting;

    private TransferSystem transferSystem;

    private NumberPlateSensor numberPlateSensor;
    private GamepadRumbler gamepadRumbler;

    private List<LynxModule> allHubs;

    private boolean autoTracking = true;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose blueRelocalizationPose = poseFactory.of(135,9, 90);

    private final Pose redRelocalizationPose = poseFactory.of(9,135, 270);
    private final DriveInputShaper driveShaper = new DriveInputShaper();
    private final Timer opmodeTimer = new Timer (110);


    @Override
    public void start() {
        driveShaper.reset();
        loopTimer.reset();
        scrabbler.retract();
        opmodeTimer.start();
    }
    @Override
    public void init() {
        numberPlateSensor = new NumberPlateSensor(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(OpModeStorage.autonomousEndPose != null ? OpModeStorage.autonomousEndPose: getDefaultStartPose());
        turretSystem = new TurretSystem(hardwareMap);
        intake = new Intake(hardwareMap);
        scrabbler = new Scrabbler(hardwareMap);
        hiveTargeting = new HiveTargeting(hardwareMap, follower);
        gamepadRumbler = new GamepadRumbler();
        transferSystem = new TransferSystem(hardwareMap);
        loopTimer = new ElapsedTime();
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }


    }

    private Pose getDefaultStartPose() {
        if (numberPlateSensor.isNumberPlateBlue()) {
            return blueRelocalizationPose;
        }
        return redRelocalizationPose;
    }

    private void processGunner(){

        if (gamepad2.rightTriggerWasPressed()) {
            transferSystem.startNectarTransfer();
        }
        else if (gamepad2.rightTriggerWasReleased()){
            transferSystem.stopNectarTransfer();
        }

        if (gamepad2.leftTriggerWasPressed()) {

            if (gamepad2.back) {
                transferSystem.startPollenTransferBackwards();
            } else{
                if (turretSystem.isPollenLauncherAtTargetRpm()) {
                    transferSystem.startPollenTransfer();

                }
            }

        }
        else if (gamepad2.leftTriggerWasReleased()){
            transferSystem.stopPollenTransfer();
        }

        if (gamepad2.leftBumperWasPressed() || gamepad2.rightBumperWasPressed()) {
            turretSystem.toggleLauncher();
            if (turretSystem.isLauncherRunning()) {
                gamepadRumbler.launcherOn(gamepad2);
            }
            else {
                gamepadRumbler.launcherOff(gamepad2);
            }
        }
        if (opmodeTimer.isExpired()) {
            gamepadRumbler.timeToPark(gamepad2);
            gamepadRumbler.timeToPark(gamepad1);
            opmodeTimer.stop();
        }

        if (gamepad2.dpadUpWasPressed()) {
            turretSystem.adjustLauncherRpm(+ 25);
        }

        if (gamepad2.dpadDownWasPressed()) {
            turretSystem.adjustLauncherRpm(- 25);
        }

        if (gamepad2.dpadLeftWasPressed()) {
            autoTracking = !autoTracking;
        }

    }

    private void processDriver() {
        if(gamepad1.left_stick_button && gamepad1.right_stick_button) {
            relocalize();
        }

        if (gamepad1.back && gamepad1.aWasPressed()){
            intake.startReverse();
        }
        else if (gamepad1.aWasPressed()){
            if(!intake.isRunning()){
                intake.start();
            }
            else{
                intake.stop();
            }
        }

        if(gamepad1.bWasPressed()){
            if(!scrabbler.isRunning()){
                scrabbler.extend();
            }
            else{
                scrabbler.retract();
            }
        }





    }

    private void relocalize() {
        if(numberPlateSensor.isNumberPlateBlue()) {
            follower.setPose(blueRelocalizationPose);
        }
        else {
            follower.setPose(redRelocalizationPose);
        }
    }

    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache(); // clear cache each loop
        }

        driveShaper.update(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );
        follower.manual(driveShaper.getForward(), driveShaper.getStrafe(), driveShaper.getTurn());
        follower.update();

        if (autoTracking) {
            double angleToTarget = hiveTargeting.getAngleToTarget();
            turretSystem.setAngle(angleToTarget);
            double distanceToTarget = hiveTargeting.getDistanceToTarget();
            turretSystem.adjustRpmForDistance(distanceToTarget);
        }


        processGunner();
        processDriver();


        telemetry.addData("Auto Tracking",autoTracking);
        turretSystem.loop(gamepad2.right_stick_x);
        turretSystem.outputTelemetry(telemetry);
        hiveTargeting.outputTelemetry(telemetry);


        loopCount++;
        telemetry.addData("Average Loop Time (ms)", loopTimer.milliseconds() / loopCount);
        
    }


}
