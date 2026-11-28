package org.firstinspires.ftc.teamcode.pedro.teleop.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.LimelightVision;

/**
 * STEP 1 — Limelight sees BIOBUZZ hive tags.
 *
 * Dpad L/R = blue/red alliance.
 * Pass: upright cell flips correctly after a tip; tx increases left→right for upright tags.
 */
@TeleOp(name = "1 Limelight Tags", group = "Pose KF")
public class KF1_LimelightTags_Test extends OpMode {

    private LimelightVision vision;
    private boolean redAlliance = true;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(50);
        vision = new LimelightVision(hardwareMap, redAlliance);
        telemetry.addLine("STEP 1: Limelight Tags");
        telemetry.addLine("Point camera at hive. Dpad L=BLUE R=RED");
        telemetry.addLine("PASS: Valid frame, correct alliance IDs, upright cell OK");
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

        telemetry.addData("STEP", "1 / Limelight Tags");
        telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
        vision.addTelemetry(telemetry);

        if (vision.hasValidFrame() && vision.getResult() != null) {
            for (LLResultTypes.FiducialResult tag : vision.getResult().getFiducialResults()) {
                int id = tag.getFiducialId();
                double range = Double.NaN;
                Double roll = null;
                Pose3D pose = tag.getTargetPoseCameraSpace();
                if (pose != null && pose.getPosition() != null) {
                    Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
                    range = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
                    if (pose.getOrientation() != null) {
                        roll = pose.getOrientation().getRoll(AngleUnit.DEGREES);
                    }
                }
                telemetry.addData("Tag " + id,
                        "tx %.1f  ty %.1f  range %.1f in  roll %s",
                        tag.getTargetXDegrees(), tag.getTargetYDegrees(), range,
                        roll == null ? "?" : String.format("%.0f", roll));
            }
        } else {
            telemetry.addLine("No valid Limelight frame — check pipeline / USB / start()");
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        vision.stop();
    }
}
