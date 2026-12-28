package org.firstinspires.ftc.teamcode.test;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subassembly.LimelightLocalizer;
import org.firstinspires.ftc.teamcode.subassembly.NumberPlateSensor;
@SuppressWarnings("unused")
@TeleOp
public class LimelightLocalizerTestOpMode extends OpMode {

    private LimelightLocalizer limelightLocalizer;
    private Follower follower;
    private NumberPlateSensor numberPlateSensor;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose blueRelocalizationPose = poseFactory.of(135,9, 90);

    private final Pose redRelocalizationPose = poseFactory.of(9,135, 270);



    @Override
    public void init() {
        numberPlateSensor = new NumberPlateSensor(hardwareMap);
        limelightLocalizer = new LimelightLocalizer(hardwareMap);
        follower = Constants.create(hardwareMap);
        follower.setPose(getDefaultStartPose());
    }

    @Override
    public void loop() {
        follower.manual(-gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x);
        follower.update();
        Pose limelightPose = limelightLocalizer.calculatePose(follower.pose());
        limelightLocalizer.outputTelemetry(telemetry);
        telemetry.addData("limelightPose", limelightPose);
        telemetry.addData("pedroPose", follower.pose());
    }
    private Pose getDefaultStartPose() {
        if (numberPlateSensor.isNumberPlateBlue()) {
            return blueRelocalizationPose;

        }
        return redRelocalizationPose;
    }
}
