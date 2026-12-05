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

@Autonomous
public class FrontOfHiveAuto extends OpMode {
    private Follower follower;
    private Intake intake;
    private TurretSystem launcher;
    private TransferSystem transfer;
    private Scrabbler scrabbler;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    protected boolean isBlueAlliance;


    // Poses
    private Pose startPose;
    private Pose controlepoint1;
    private Pose medianPose;
    private Pose parkPose;

    // Path methods
    private Path startPoseTomedianPose() {
        return line(startPose, medianPose).linear(startPose, medianPose);
    }

    private Path medianposeToParkpose() {
        return curve(medianPose, controlepoint1, parkPose).linear(medianPose, parkPose);
    }

    private Command autoRoutine() {
        return sequential(
                scrabbler.getRaiseCommand(),
                launcher.getWaitForLauncherInitCommand(),
                launcher.getStartLauncherCommand(),
                new SleepCommand(4.0),
                transfer.getStartTransferCommand(),
                intake.getStartIntakeCommand(),
                new SleepCommand(3.0),
                transfer.getStopTransferCommand(),
                launcher.getStopLauncherCommand(),
                intake.getStopIntakeCommand(),
                follow(follower, startPoseTomedianPose()),
                follow(follower, medianposeToParkpose())

        );
    }

    private void setUpPoses() {
        if (isBlueAlliance) {
            startPose = poseFactory.of(82, 131, 270);
            medianPose = poseFactory.of(117, 73, 270);
            parkPose = poseFactory.of(128, 45, 270);
            controlepoint1 = poseFactory.of(109, 103, 270);
        } else {
            startPose = poseFactory.of(59.5, 10.5, 90);
            medianPose = poseFactory.of(9.5, 45.5, 90);
            parkPose = poseFactory.of(12.5, 93.5, 90);
            controlepoint1 = poseFactory.of(12.5, 93.5, 90);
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
        launcher.setLauncherRpm(4950);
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