package org.firstinspires.ftc.teamcode.pedro.teleop.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Drivetrain;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Turret;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.VisionPortalCamera;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

/**
 *
 * During INIT: X = blue alliance, B = red alliance.
 * The turret turns by itself to face your hive.
 * If it can't see the hive, the turret stays where it is.
 * use A to center the turret.
 */
@TeleOp(name = "Arducam AprilTag Test")
public class ArducamVisionPortal extends OpMode {
    private VisionPortalCamera arducam;
    private Turret turret;
    private Shooter shooter;
    private Drivetrain drive;
    private boolean blueAlliance = true;

    @Override
    public void init() {
        turret = new Turret(hardwareMap);
        drive = new Drivetrain(hardwareMap);

        arducam = new VisionPortalCamera(hardwareMap);
        shooter = new Shooter(hardwareMap);
        FtcDashboard.getInstance().startCameraStream(arducam.getPortal(), 15);
    }

    @Override
    public void init_loop() {
        if (gamepad1.b) blueAlliance = false;
        if (gamepad1.x) blueAlliance = true;

        arducam.update();
        telemetry.addData("Alliance (X = blue, B = red)", blueAlliance ? "BLUE" : "RED");
        showTags();
    }


    @Override
    public void loop() {
        drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        arducam.update();
        boolean seesHive = arducam.aimTurret(turret, !blueAlliance);
        shooter.setTargetVelocity(1635);
        shooter.setRunning(true);
        shooter.update();

        telemetry.addData("Alliance", blueAlliance ? "BLUE" : "RED");
        telemetry.addData("Sees hive", seesHive ? "YES" : "no");
        telemetry.addData("Locked cell", arducam.getLockedCell());
        telemetry.addData("Hive is off by (deg)", "%.1f", arducam.getHiveBearing(!blueAlliance));
        telemetry.addData("Turret angle", "%.1f", turret.getFacingDegrees());
        telemetry.addData("FPS", arducam.getPortal().getFps());
        telemetry.addData("Shooter speed", "%.0f / %.0f", shooter.getVelocity(), shooter.getTargetVelocity());
        showTags();
    }

    private void showTags() {
        for (AprilTagDetection detection : arducam.getDetectedTags()) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;
                // Debug: margin must be 20+, roll must be under 90 (else it's skipped for aiming).
                if (tag.ftcPose != null) {
                    telemetry.addLine(String.format("Tag %d  margin %.0f  roll %.0f  bearing %.1f",
                            tag.id, tag.decisionMargin, tag.ftcPose.roll, tag.ftcPose.bearing));
                } else {
                    telemetry.addLine(String.format("Tag %d  margin %.0f  (no pose)", tag.id, tag.decisionMargin));
                }
            }
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
        arducam.close();
        shooter.stop();
    }
}
