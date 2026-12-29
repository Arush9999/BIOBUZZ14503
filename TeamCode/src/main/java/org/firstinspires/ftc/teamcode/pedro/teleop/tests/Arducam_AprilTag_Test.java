package org.firstinspires.ftc.teamcode.pedro.teleop.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.teleop.methods.ArducamVision;

/**
 * Live Arducam OV9281 AprilTag check.
 * <p>
 * Camera feed:
 * <ul>
 *   <li>Driver Station → ⋮ menu → Camera Stream</li>
 *   <li>RC phone / HDMI / scrcpy LiveView (on-device preview)</li>
 *   <li>FTC Dashboard → Camera Stream (same portal)</li>
 * </ul>
 * Tag outlines / IDs are drawn on the stream when LIVE_VIEW is on.
 * Telemetry shows hive upright-cell logic plus every raw detection.
 * <p>
 * Controls: D-pad Left = Blue, Right = Red.
 * Bumper L/R = exposure −/+ 1 ms. Trigger L/R = gain −/+.
 */
@TeleOp(name = "Arducam AprilTag Test", group = "Testing")
public class Arducam_AprilTag_Test extends LinearOpMode {

    private ArducamVision vision;
    private boolean lastLeft = false;
    private boolean lastRight = false;
    private boolean lastBumpL = false;
    private boolean lastBumpR = false;
    private boolean lastTrigL = false;
    private boolean lastTrigR = false;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(50);

        vision = new ArducamVision(hardwareMap, true);
        FtcDashboard.getInstance().startCameraStream(vision.getVisionPortal(), 0);

        telemetry.addLine("ARDUCAM APRILTAG TEST");
        telemetry.addLine("Config camera name: Webcam 1 (or Arducam)");
        telemetry.addLine("Feed: DS ⋮ → Camera Stream");
        telemetry.addLine("Also: RC LiveView / FTC Dashboard");
        telemetry.addLine("D-pad L/R = Blue / Red alliance");
        telemetry.addLine("Bumpers = exposure  |  Triggers = gain");
        telemetry.update();

        while (!isStarted() && !isStopRequested()) {
            handleAlliance();
            vision.update();
            showStatus("INIT — press START");
            sleep(20);
        }

        if (isStopRequested()) {
            vision.close();
            return;
        }

        vision.start();

        while (opModeIsActive()) {
            handleAlliance();
            handleExposureGain();
            vision.update();
            showStatus("RUNNING");
            sleep(20);
        }

        FtcDashboard.getInstance().stopCameraStream();
        vision.close();
    }

    private void handleAlliance() {
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;
        if (left && !lastLeft) {
            vision.setRedAlliance(false);
        }
        if (right && !lastRight) {
            vision.setRedAlliance(true);
        }
        lastLeft = left;
        lastRight = right;
    }

    private void handleExposureGain() {
        boolean bumpL = gamepad1.left_bumper;
        boolean bumpR = gamepad1.right_bumper;
        boolean trigL = gamepad1.left_trigger > 0.25;
        boolean trigR = gamepad1.right_trigger > 0.25;

        if (bumpL && !lastBumpL) {
            ArducamVision.EXPOSURE_MS = Math.max(1.0, ArducamVision.EXPOSURE_MS - 1.0);
        }
        if (bumpR && !lastBumpR) {
            ArducamVision.EXPOSURE_MS += 1.0;
        }
        if (trigL && !lastTrigL) {
            if (ArducamVision.GAIN < 0) {
                ArducamVision.GAIN = 0;
            } else {
                ArducamVision.GAIN = Math.max(0.0, ArducamVision.GAIN - 5.0);
            }
        }
        if (trigR && !lastTrigR) {
            if (ArducamVision.GAIN < 0) {
                ArducamVision.GAIN = 5.0;
            } else {
                ArducamVision.GAIN += 5.0;
            }
        }

        lastBumpL = bumpL;
        lastBumpR = bumpR;
        lastTrigL = trigL;
        lastTrigR = trigR;
    }

    private void showStatus(String phase) {
        telemetry.addData("Phase", phase);
        telemetry.addLine("Feed: DS ⋮ Camera Stream  |  Dashboard Camera Stream");
        vision.addTelemetry(telemetry);
        telemetry.addLine("--- raw detections ---");
        vision.addRawDetectionTelemetry(telemetry);
        telemetry.addData("Tunables", "exp %.0f ms  gain %.0f  dec %.1f",
                ArducamVision.EXPOSURE_MS, ArducamVision.GAIN, ArducamVision.DECIMATION);
        telemetry.update();
    }
}
