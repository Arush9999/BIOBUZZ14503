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

import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_Y;

/**
 * STEP 5 — Pinpoint / Pedro odometry only (no vision, no Kalman).
 *
 * Sticks = drive. A = reset to start. Drive a known path (e.g. 24" forward) and check pose.
 * PASS: Short moves stay within ~1 in; heading stable when spinning in place about center.
 */
@TeleOp(name = "5 Pedro Odometry", group = "Pose KF")
public class KF5_PedroOdometry_Test extends OpMode {

    private Follower follower;
    private Drivetrain drive;
    private boolean lastReset = false;
    private double startX;
    private double startY;
    private double startH;
    private double maxDrift = 0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(50);
        follower = Constants.create(hardwareMap);
        drive = new Drivetrain(hardwareMap);
        resetPose();
        telemetry.addLine("STEP 5: Pedro / Pinpoint only");
        telemetry.addLine("Sticks drive | A reset start");
        telemetry.addLine("PASS: 24in move ≈24in on telemetry; spin keeps XY near start");
        telemetry.update();
    }

    @Override
    public void loop() {
        drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        follower.update();

        boolean reset = gamepad1.a;
        if (reset && !lastReset) {
            resetPose();
        }
        lastReset = reset;

        Pose pose = follower.pose();
        double dist = Math.hypot(pose.x() - startX, pose.y() - startY);
        if (Math.abs(-gamepad1.left_stick_y) < 0.05
                && Math.abs(gamepad1.left_stick_x) < 0.05
                && Math.abs(gamepad1.right_stick_x) > 0.2) {
            // Spinning — track XY drift from start.
            maxDrift = Math.max(maxDrift, dist);
        }

        telemetry.addData("STEP", "5 / Pedro Odometry");
        telemetry.addData("Pose", "%.2f, %.2f @ %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Delta from reset", "%.2f in  (dx %.2f, dy %.2f)",
                dist, pose.x() - startX, pose.y() - startY);
        telemetry.addData("Spin XY drift (max)", "%.2f in", maxDrift);
        telemetry.addLine("Tip: drive onto a tape line, read inches traveled");
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
    }

    private void resetPose() {
        follower.setPose(PoseFactory.degrees().of(START_X, START_Y, START_HEADING_DEG));
        startX = START_X;
        startY = START_Y;
        startH = START_HEADING_DEG;
        maxDrift = 0;
    }
}
