package org.firstinspires.ftc.teamcode.pedro.teleop.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.misc.Constants;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.LimelightVision;

import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.AUDIENCE_GOAL_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_GOAL_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_START_OFFSET_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.LL_CAMERA_FORWARD_IN;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.LL_CAMERA_RIGHT_IN;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_GOAL_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_START_FAR_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_START_FAR_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_START_NEAR_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_START_NEAR_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_START_NEAR_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SCORING_GOAL_Y;

/**
 * STEP 3 — Geometry pose from hive tags (offsets applied). No Kalman write-back.
 *
 * Place robot on a known tile (default near start). A = reseeds Pinpoint to that pose
 * so heading fed into the estimator is correct. Dpad L/R alliance; U/D near/far start.
 *
 * PASS: Hive pose within ~3–6 in of known Pinpoint pose while stationary and seeing ≥2 tags.
 */
@TeleOp(name = "3 Hive Pose Estimate", group = "Pose KF")
public class KF3_HivePose_Test extends OpMode {

    private Follower follower;
    private LimelightVision vision;
    private boolean redAlliance = true;
    private boolean startNear = true;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(50);
        follower = Constants.create(hardwareMap);
        vision = new LimelightVision(hardwareMap, redAlliance);
        applyKnownPose();
        telemetry.addLine("STEP 3: Hive Pose (tag offsets)");
        telemetry.addLine("Park on known start. A = reset Pinpoint to start.");
        telemetry.addLine("Dpad U/D near/far | L/R alliance");
        telemetry.addLine("Tune LL_CAMERA_* and TagGeometry on Dashboard");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_up) {
            startNear = true;
        }
        if (gamepad1.dpad_down) {
            startNear = false;
        }
        if (gamepad1.dpad_left) {
            redAlliance = false;
            vision.setAlliance(false);
        }
        if (gamepad1.dpad_right) {
            redAlliance = true;
            vision.setAlliance(true);
        }
        applyKnownPose();
        telemetry.addData("Known start", "%.0f, %.0f @ %.0f  %s %s",
                startX(), startY(), startHeading(),
                redAlliance ? "RED" : "BLUE", startNear ? "NEAR" : "FAR");
        telemetry.addData("Goal openings", "aud (%.1f,%.0f)  score (%.1f,%.0f)",
                goalX(), AUDIENCE_GOAL_Y, goalX(), SCORING_GOAL_Y);
        telemetry.update();
    }

    @Override
    public void start() {
        vision.start();
        applyKnownPose();
    }

    @Override
    public void loop() {
        follower.update();

        if (gamepad1.a) {
            applyKnownPose();
        }
        if (gamepad1.dpad_left) {
            redAlliance = false;
            vision.setAlliance(false);
        }
        if (gamepad1.dpad_right) {
            redAlliance = true;
            vision.setAlliance(true);
        }

        Pose odo = follower.pose();
        double headingDeg = Math.toDegrees(odo.heading());
        vision.feedRobotOrientation(headingDeg);
        vision.update();

        LimelightVision.PedroPose hive = vision.estimatePedroPoseFromHiveTags(headingDeg);

        telemetry.addData("STEP", "3 / Hive Pose Estimate");
        telemetry.addData("Cam mount", "fwd %.1f  right %.1f",
                LL_CAMERA_FORWARD_IN, LL_CAMERA_RIGHT_IN);
        telemetry.addData("Known / Pinpoint", "%.1f, %.1f @ %.0f",
                odo.x(), odo.y(), headingDeg);

        if (hive != null) {
            double err = Math.hypot(hive.x - odo.x(), hive.y - odo.y());
            telemetry.addData("Hive pose", "%.1f, %.1f  tags=%d",
                    hive.x, hive.y, hive.tagCount);
            telemetry.addData("Error vs Pinpoint", "%.1f in  (dx %.1f, dy %.1f)",
                    err, hive.x - odo.x(), hive.y - odo.y());
            telemetry.addData("PASS?", err < 6.0 ? "YES (<6 in)" : "NO — tune offsets / camera");
        } else {
            telemetry.addLine("Hive pose: — (need upright alliance tags)");
        }

        vision.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        vision.stop();
    }

    private void applyKnownPose() {
        follower.setPose(PoseFactory.degrees().of(startX(), startY(), startHeading()));
    }

    private double startX() {
        return RED_START_NEAR_X + (redAlliance ? 0 : BLUE_START_OFFSET_X);
    }

    private double startY() {
        return startNear ? RED_START_NEAR_Y : RED_START_FAR_Y;
    }

    private double startHeading() {
        return startNear ? RED_START_NEAR_HEADING_DEG : RED_START_FAR_HEADING_DEG;
    }

    private double goalX() {
        return redAlliance ? RED_GOAL_X : BLUE_GOAL_X;
    }
}
