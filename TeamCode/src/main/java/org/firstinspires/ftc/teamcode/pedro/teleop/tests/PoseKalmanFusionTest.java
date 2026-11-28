package org.firstinspires.ftc.teamcode.pedro.teleop.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.misc.Constants;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Drivetrain;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.LimelightVision;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.TagGeometry;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.VisionOdometryFusion;

import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_Y;

/**
 * STEP 6 — Full Kalman: Pinpoint predict + hive-geometry (or MegaTag) update.
 *
 * Sticks = drive | A = reset pose | Y = fusion on/off | Dpad L/R alliance
 *
 * PASS:
 *  - Stationary with tags: status FUSED, innov small, pose stays put
 *  - Drive away from tags: odometry carries pose; σ grows
 *  - Re-acquire tags slowly: gentle pull back, no 2-ft teleports (unless HARD RESET)
 */
@TeleOp(name = "6 Pose Kalman Fusion", group = "Pose KF")
public class PoseKalmanFusionTest extends OpMode {

    private Follower follower;
    private Drivetrain drive;
    private LimelightVision vision;
    private VisionOdometryFusion fusion;

    private boolean lastReset = false;
    private boolean lastToggle = false;
    private boolean redAlliance = true;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(50);

        follower = Constants.create(hardwareMap);
        follower.setPose(PoseFactory.degrees().of(START_X, START_Y, START_HEADING_DEG));

        drive = new Drivetrain(hardwareMap);
        vision = new LimelightVision(hardwareMap, redAlliance);
        fusion = new VisionOdometryFusion(vision, follower);

        telemetry.addLine("STEP 6: Pose Kalman Fusion");
        telemetry.addLine("Sticks drive | A reset | Y fusion on/off | L/R alliance");
        telemetry.addLine("Run steps 1–5 first. Tune KF_* on Dashboard.");
        telemetry.update();
    }

    @Override
    public void start() {
        vision.start();
        fusion.resetToOdometry();
    }

    @Override
    public void loop() {
        drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        follower.update();
        fusion.update();

        boolean reset = gamepad1.a;
        if (reset && !lastReset) {
            follower.setPose(PoseFactory.degrees().of(START_X, START_Y, START_HEADING_DEG));
            fusion.resetToOdometry();
        }
        lastReset = reset;

        boolean toggle = gamepad1.y;
        if (toggle && !lastToggle) {
            fusion.setEnabled(!fusion.isEnabled());
            if (fusion.isEnabled()) {
                fusion.resetToOdometry();
            }
        }
        lastToggle = toggle;

        if (gamepad1.dpad_left && redAlliance) {
            redAlliance = false;
            vision.setAlliance(false);
        }
        if (gamepad1.dpad_right && !redAlliance) {
            redAlliance = true;
            vision.setAlliance(true);
        }

        Pose pose = follower.pose();
        double headingDeg = Math.toDegrees(pose.heading());
        // fusion.update() already polled vision; read cached estimates for compare
        LimelightVision.PedroPose hive = vision.estimatePedroPoseFromHiveTags(headingDeg);
        LimelightVision.PedroPose mt = vision.getBotposePedroInches();

        telemetry.addData("STEP", "6 / Pose Kalman Fusion");
        telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
        telemetry.addData("Fused Pedro", "%.1f, %.1f @ %.0f",
                pose.x(), pose.y(), headingDeg);
        if (hive != null) {
            telemetry.addData("Hive+offsets", "%.1f, %.1f  n=%d",
                    hive.x, hive.y, hive.tagCount);
        } else {
            telemetry.addLine("Hive+offsets: —");
        }
        if (mt != null) {
            telemetry.addData("MegaTag", "%.1f, %.1f  n=%d", mt.x, mt.y, mt.tagCount);
        }
        telemetry.addData("Tag offsets", "outer %.2f  inner %.2f",
                TagGeometry.TAG_OUTER_IN, TagGeometry.TAG_INNER_IN);
        fusion.addTelemetry(telemetry);
        vision.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        vision.stop();
        drive.stop();
    }
}
