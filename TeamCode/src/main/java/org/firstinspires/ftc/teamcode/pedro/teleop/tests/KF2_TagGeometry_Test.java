package org.firstinspires.ftc.teamcode.pedro.teleop.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.teleop.methods.LimelightVision;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.TagGeometry;

/**
 * STEP 2 — Fig 9-15 offsets → known field XY per tag + opening-center tx fit.
 *
 * Dpad L/R = alliance. Tune TAG_OUTER/INNER / CLUSTER_TO_OPENING / FACE_INSET on Dashboard.
 * Pass: tag field XYs sit ±2.75/±6.5 from opening; fit tx ~0 when aimed at opening center.
 */
@TeleOp(name = "2 Tag Geometry Offsets", group = "Pose KF")
public class KF2_TagGeometry_Test extends OpMode {

    private LimelightVision vision;
    private boolean redAlliance = true;
    private final int[] slots = new int[4];
    private final double[] txs = new double[4];
    private final double[] kOut = new double[1];

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(50);
        vision = new LimelightVision(hardwareMap, redAlliance);
        telemetry.addLine("STEP 2: Tag Geometry Offsets");
        telemetry.addLine("Aim at upright cell. Check field XY vs opening.");
        telemetry.addLine("Tune TagGeometry on FTC Dashboard");
        telemetry.update();
    }

    @Override
    public void start() {
        vision.start();
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_left) {
            redAlliance = false;
            vision.setAlliance(false);
        }
        if (gamepad1.dpad_right) {
            redAlliance = true;
            vision.setAlliance(true);
        }

        vision.update();
        int cell = vision.getUprightCell();

        telemetry.addData("STEP", "2 / Tag Geometry");
        telemetry.addData("Alliance / upright cell", "%s / %d",
                redAlliance ? "RED" : "BLUE", cell);
        telemetry.addData("Offsets (in)", "outer %.2f  inner %.2f  open %.2f  inset %.2f",
                TagGeometry.TAG_OUTER_IN, TagGeometry.TAG_INNER_IN,
                TagGeometry.CLUSTER_TO_OPENING_IN, TagGeometry.FACE_INSET_IN);

        if (cell >= 0) {
            int n = vision.collectUprightTagTx(cell, slots, txs);
            double fit = TagGeometry.fitCenterTx(slots, txs, n, vision.getLastFitK(), kOut);
            telemetry.addData("Opening-center tx", "%.2f deg (n=%d, k=%.2f)",
                    fit, n, kOut[0]);
            telemetry.addData("Vision uprightGoalCenterTx", "%.2f",
                    vision.uprightGoalCenterTx(cell));

            int base = redAlliance ? (cell == 0 ? 30 : 34) : (cell == 0 ? 38 : 42);
            for (int slot = 0; slot < 4; slot++) {
                int id = base + slot;
                double[] xy = TagGeometry.tagFieldXy(id, redAlliance);
                double tx = vision.readTx(id);
                if (xy != null) {
                    telemetry.addData("Tag " + id + " field",
                            "slot %d  XY %.1f, %.1f  tx %s",
                            slot, xy[0], xy[1],
                            Double.isFinite(tx) ? String.format("%.1f", tx) : "—");
                }
            }
        } else {
            telemetry.addLine("No upright alliance cell — tip hive / check alliance");
        }

        vision.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        vision.stop();
    }
}
