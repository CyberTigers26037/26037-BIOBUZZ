package org.firstinspires.ftc.teamcode.subassembly;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

public class LimelightLocalizer {
    private final NumberPlateSensor numberPlateSensor;



    private enum FIELD_HALF {
        AUDIENCE,
        SCORING
    }

    private static final int BLUE_AUDIENCE_PIPELINE = 0;
    private static final int BLUE_SCORING_PIPELINE = 1;
    private static final int RED_AUDIENCE_PIPELINE = 2;
    private static final int RED_SCORING_PIPELINE = 3;
    private FIELD_HALF lastFieldHalf;
    private int lastLimelightPipeline;
    private Pose3D lastBotpose;
    private boolean lastResultValid;
    private final Limelight3A limelight;


    public LimelightLocalizer(HardwareMap hardwareMap) {
        numberPlateSensor = new NumberPlateSensor(hardwareMap);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();
    }
    private FIELD_HALF getFieldHalf(Pose robotPose) {
        if(robotPose.y() >= 72) {
            return FIELD_HALF.SCORING;
        }
        else {
            return FIELD_HALF.AUDIENCE;
        }
    }

    private int getLimelightPipeline(FIELD_HALF fieldHalf) {
        if (numberPlateSensor.isNumberPlateBlue()) {
            if (fieldHalf == FIELD_HALF.AUDIENCE) {
                return BLUE_AUDIENCE_PIPELINE;
            }
            else {
                return BLUE_SCORING_PIPELINE;
            }
        }
        else {
            if (fieldHalf == FIELD_HALF.AUDIENCE) {
                return RED_AUDIENCE_PIPELINE;
            }
            else {
                return RED_SCORING_PIPELINE;
            }
        }
    }
    public Pose calculatePose (Pose robotPose) {
        FIELD_HALF fieldHalf = getFieldHalf(robotPose);
        int limelightPipeline = getLimelightPipeline(fieldHalf);
        Pose calculatedPose = null;
        if (limelightPipeline != lastLimelightPipeline) {
            limelight.pipelineSwitch(limelightPipeline);
        }

        // 1. Send Pedro heading to Limelight (converted to FTC degrees)
        double yawDeg = Math.toDegrees(robotPose.heading() + (Math.PI / 2.0));
        limelight.updateRobotOrientation(yawDeg);

        // 2. Read MegaTag 2 pose and convert to Pedro Pose
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            Pose3D botpose = result.getBotpose_MT2();
            if (botpose != null) {
                double pedroX = (botpose.getPosition().y * 39.37) + 72.0;
                double pedroY = 72.0 - (botpose.getPosition().x * 39.37);

                // Update Pedro's X and Y while keeping Pedro's current heading
                calculatedPose = new Pose(pedroX, pedroY, robotPose.heading());
            }
            lastBotpose = botpose;
            lastResultValid = true;
        }
        else {
            lastResultValid = false;
        }

        lastFieldHalf = fieldHalf;
        lastLimelightPipeline = limelightPipeline;
        return calculatedPose;
    }
    public void outputTelemetry (Telemetry telemetry) {
        telemetry.addData("fieldHalf", lastFieldHalf);
        telemetry.addData("limelightPipeline", lastLimelightPipeline);
        telemetry.addData("lastBotpose", lastBotpose);
        telemetry.addData("lastResultValid", lastResultValid);
    }
}
