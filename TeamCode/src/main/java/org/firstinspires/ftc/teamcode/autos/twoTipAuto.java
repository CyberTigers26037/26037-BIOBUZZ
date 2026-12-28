package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.SleepCommand;
import org.firstinspires.ftc.teamcode.subassembly.Intake;
import org.firstinspires.ftc.teamcode.subassembly.Scrabbler;
import org.firstinspires.ftc.teamcode.subassembly.TransferSystem;
import org.firstinspires.ftc.teamcode.subassembly.TurretSystem;
import org.firstinspires.ftc.teamcode.subassembly.NumberPlateSensor;
import org.firstinspires.ftc.teamcode.subassembly.HiveTargeting;

@Autonomous
public class twoTipAuto extends OpMode {
    private Follower follower;
    private Intake intake;
    private TurretSystem launcher;
    private TransferSystem transfer;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private HiveTargeting hiveTargeting;
    private Scrabbler scrabbler;

    protected boolean isBlueAlliance;




    // Poses
    private Pose startPose;
    private Pose parkPose;
    private Pose garden;
    private Pose gardenIntake;
    private Pose armDropPose;
    private Pose flower;
    private Pose flower2;
    private Pose intakeFlower;
    private Pose launch;
    private Pose startLaunch;
    private Pose back;
    private Pose forth;




    // Path methods
    private Path startToGarden() {
        return line(startPose, garden).linear(startPose, garden);
    }
    private Path gardenToGardenIntake(){
        return line(garden, gardenIntake).linear(garden, gardenIntake);
    }
    private Path gardenIntakeToStartLaunch() {
        return line(gardenIntake, startLaunch).linear(gardenIntake, startLaunch);
    }
    private Path startLauncherToArmDropPose() {
        return line(startLaunch, armDropPose).linear(startLaunch, armDropPose);
    }
    private Path armDropPoseToFlower() {
        return line(armDropPose, flower).linear(armDropPose, flower);
    }
    private Path flowerToFlower2() {
        return line(flower,  flower2).linear(flower,  flower2);
    }
    private Path flower2ToIntakeFlower() {
        return line(flower2,  intakeFlower).linear(flower2,  intakeFlower);
    }
    private Path intakeFlowerToFlower2(){
        return line(intakeFlower, flower2).linear(intakeFlower, flower2);
    }
    private Path flower2ToLaunch() {
        return line(flower2,  launch).linear(flower2,  launch);
    }
    private Path launchToparkPose() {
        return line(launch,  parkPose).linear(launch,  parkPose);
    }

    private Command startAutoTarget(){
        return Command.build()
                .setStart(() -> {
                    double angleToTarget = hiveTargeting.getAngleToTarget();
                    launcher.setAngle(angleToTarget);
                    double distanceToTarget = hiveTargeting.getDistanceToTarget();
                    launcher.adjustRpmForDistance(distanceToTarget);
                })
                .setDone(() -> true);
    }
    private Command autoRoutine() {
        return sequential(
                scrabbler.getRetractCommand(),
                launcher.getWaitForLauncherInitCommand(),
                launcher.getStartLauncherCommand(),
                startAutoTarget(),
                new SleepCommand(3.0),
                transfer.getStartTransferCommand(),
                intake.getStartIntakeCommand(),
                new SleepCommand(2.0),
                transfer.getStopTransferCommand(),
                launcher.getStopLauncherCommand(),
                intake.getStopIntakeCommand(),
                follow(follower, startToGarden()),
                intake.getStartIntakeCommand(),
                follow(follower, gardenToGardenIntake()),
                new SleepCommand(1.0),
                intake.getStopIntakeCommand(),
                follow(follower, gardenIntakeToStartLaunch()),
                // Other side of the Feild
                launcher.getStartLauncherCommand(),
                startAutoTarget(),
                new SleepCommand(3.0),
                transfer.getStartTransferCommand(),
                intake.getStartIntakeCommand(),
                new SleepCommand(2.0),
                follow(follower, startLauncherToArmDropPose()),
                launcher.getStopLauncherCommand(),
                transfer.getStopTransferCommand(),
                intake.getStopIntakeCommand(),
                follow(follower, armDropPoseToFlower()),
                follow(follower, flowerToFlower2()),
                scrabbler.getExtendCommand(),
                new SleepCommand(0.5),
                follow(follower, flower2ToIntakeFlower()),
                intake.getStartIntakeCommand(),
                new SleepCommand(1.0),
                follow(follower, intakeFlowerToFlower2()),
                follow(follower, flower2ToIntakeFlower()),
                new SleepCommand(1.0),
                follow(follower, intakeFlowerToFlower2()),
                new SleepCommand(1.0),
                intake.getStopIntakeCommand(),
                scrabbler.getRetractCommand(),
                follow(follower, flower2ToLaunch()),
                startAutoTarget(),
                launcher.getStartLauncherCommand(),
                new SleepCommand(2.0),
                intake.getStartIntakeCommand(),
                transfer.getStartTransferCommand(),
                new SleepCommand(2.0),
                transfer.getStopTransferCommand(),
                launcher.getStopLauncherCommand(),
                intake.getStopIntakeCommand(),
                follow(follower, launchToparkPose())
                // isBlue?
        );
    }

    private void setUpPoses() {
        if(isBlueAlliance) {
            startPose = poseFactory.of(109, 131, 270);
            garden = poseFactory.of(131, 119, 90);
            gardenIntake = poseFactory.of(132, 126, 90);
            startLaunch = poseFactory.of(108, 9, 90);
            armDropPose = poseFactory.of(108, 18, 90);
            flower = poseFactory.of(90, 34, 270);
            flower2 = poseFactory.of(90, 25, 270);
            intakeFlower = poseFactory.of(89, 15, 270);
            launch = poseFactory.of(108, 9, 90);
            parkPose = poseFactory.of(129, 23, 180);
        }
        else {
            startPose = poseFactory.of(109, 131, 270);
            garden = poseFactory.of(131, 119, 90);
            gardenIntake = poseFactory.of(132, 126, 90);
            startLaunch = poseFactory.of(108, 9, 90);
            armDropPose = poseFactory.of(108, 18, 90);
            flower = poseFactory.of(90, 34, 270);
            flower2 = poseFactory.of(90, 25, 270);
            intakeFlower = poseFactory.of(89, 17, 270);
            launch = poseFactory.of(108, 9, 90);
            parkPose = poseFactory.of(129, 23, 180);
        }
    }

    @Override
    public void init() {
        NumberPlateSensor numberPlateSensor = new NumberPlateSensor(hardwareMap);
        isBlueAlliance = numberPlateSensor.isNumberPlateBlue();

        setUpPoses();

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        intake = new Intake(hardwareMap);
        launcher = new TurretSystem(hardwareMap);
        transfer = new TransferSystem(hardwareMap);
        launcher.setLauncherRpm(4020);
        hiveTargeting = new HiveTargeting(hardwareMap, follower);
        scrabbler = new Scrabbler(hardwareMap);
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        launcher.loop(0);
        Scheduler.execute();
        // add your other methods needed in the loop here

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();

    }


    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose(); //saves your position in that file
    }
}
