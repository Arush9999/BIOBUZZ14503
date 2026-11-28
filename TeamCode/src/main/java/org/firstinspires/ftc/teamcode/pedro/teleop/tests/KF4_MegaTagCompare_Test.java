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

import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.LL_FIELD_ORIGIN_OFFSET_IN;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.LL_YAW_OFFSET_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_Y;

/**
 * STEP 4 — Hive-geometry pose vs Limelight MegaTag2 (no Kalman).
 *
 * Sticks = drive. A = reset start pose. Dpad L/R alliance.
 * PASS: When parked on a known pose, hive+offsets is closer than MegaTag (or both agree).
 * If MegaTag is wildly wrong, fix LL_FIELD_ORIGIN_OFFSET_IN / LL_YAW_OFFSET_DEG / fmap.
 */
@TeleOp(name = "4 MegaTag vs Hive", group = "Pose KF")
public class KF4_MegaTagCompare_Test extends OpMode {

    private Follower follower;
    private Drivetrain drive;
    private LimelightVision vision;
    private boolean redAlliance = true;
    private boolean lastReset = false;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(50);
        follower = Constants.create(hardwareMap);
        follower.setPose(PoseFactory.degrees().of(START_X, START_Y, START_HEADING_DEG));
        drive = new Drivetrain(hardwareMap);
        vision = new LimelightVision(hardwareMap, redAlliance);
        telemetry.addLine("STEP 4: MegaTag vs Hive geometry");
        telemetry.addLine("Sticks drive | A reset | L/R alliance");
        telemetry.update();
    }

    @Override
    public void start() {
        vision.start();
    }

    @Override
    public void loop() {
        drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        follower.update();

        boolean reset = gamepad1.a;
        if (reset && !lastReset) {
            follower.setPose(PoseFactory.degrees().of(START_X, START_Y, START_HEADING_DEG));
        }
        lastReset = reset;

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
        LimelightVision.PedroPose mt = vision.getBotposePedroInches();

        telemetry.addData("STEP", "4 / MegaTag vs Hive");
        telemetry.addData("LL frame", "origin+%.0f  yawOff %.0f",
                LL_FIELD_ORIGIN_OFFSET_IN, LL_YAW_OFFSET_DEG);
        telemetry.addData("Pinpoint", "%.1f, %.1f @ %.0f",
                odo.x(), odo.y(), headingDeg);

        if (hive != null) {
            telemetry.addData("Hive+offsets", "%.1f, %.1f  n=%d  err %.1f",
                    hive.x, hive.y, hive.tagCount,
                    Math.hypot(hive.x - odo.x(), hive.y - odo.y()));
        } else {
            telemetry.addLine("Hive+offsets: —");
        }
        if (mt != null) {
            telemetry.addData("MegaTag", "%.1f, %.1f  n=%d  err %.1f",
                    mt.x, mt.y, mt.tagCount,
                    Math.hypot(mt.x - odo.x(), mt.y - odo.y()));
        } else {
            telemetry.addLine("MegaTag: —");
        }
        if (hive != null && mt != null) {
            telemetry.addData("Hive−MegaTag", "%.1f, %.1f",
                    hive.x - mt.x, hive.y - mt.y);
        }

        vision.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        vision.stop();
        drive.stop();
    }
}
