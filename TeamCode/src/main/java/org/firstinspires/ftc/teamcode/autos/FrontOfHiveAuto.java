package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import static com.pedropathing.api.Paths.curve;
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
public class FrontOfHiveAuto extends OpMode {
    private Follower follower;
    private Intake intake;
    private TurretSystem launcher;
    private TransferSystem transfer;
    private Scrabbler scrabbler;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private HiveTargeting hiveTargeting;


    protected boolean isBlueAlliance;


    // Poses
    private Pose startPose;
    private Pose armDropPose;
    private Pose controlePoint1;
    private Pose parkPose;

    // Path methods

    private Path startPoseToArmDropPose() {
        return line(startPose, armDropPose).linear(startPose, armDropPose);
    }
    private Path armDroPoseToParkPose() {
        return curve(armDropPose, controlePoint1, parkPose).linear(armDropPose, parkPose);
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
                launcher.getStopLauncherCommand(),
                intake.getStopIntakeCommand(),
                new SleepCommand(3.0),
                transfer.getStopTransferCommand(),
                follow(follower, startPoseToArmDropPose()),
                follow(follower, armDroPoseToParkPose())



        );
    }

    private void setUpPoses() {
        if (isBlueAlliance) {
            startPose = poseFactory.of(85, 131, 270);
            armDropPose = poseFactory.of(85, 127, 270);
            controlePoint1 = poseFactory.of(119, 107, 270);
            parkPose = poseFactory.of(127, 47, 270);

        } else {
            startPose = poseFactory.of(59.5, 10.5, 90);
            armDropPose = poseFactory.of(60.5, 18.5, 90);
            controlePoint1 = poseFactory.of(22.5, 34.5, 90);
            parkPose = poseFactory.of(14.5, 94.5, 90);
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
        launcher.setLauncherRpm(3625);
        scrabbler = new Scrabbler(hardwareMap);
        hiveTargeting = new HiveTargeting(hardwareMap, follower);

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