package org.firstinspires.ftc.teamcode.pedro.teleop.tests;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.groups.Groups.parallel;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.teleop.methods.HiveTurretAimIvy;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.LimelightVision;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Turret;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.VisionTurretAimIvy;

/**
 * Ivy aim test using the Ivy aim classes. Camera read, measure, adjust, buttons and telemetry
 * are separate Ivy commands running in parallel; loop() only calls Scheduler.execute().
 *
 * DPAD L/R = alliance | A = aim on/off | B = switch Vision aim / Hive aim | X = center turret
 */
@TeleOp(name = "Ivy Aim Test", group = "tests")
public class IvyAimTest extends OpMode {

    private LimelightVision vision;
    private Turret turret;
    private VisionTurretAimIvy visionAim;
    private HiveTurretAimIvy hiveAim;

    private boolean redAlliance = true;
    private boolean aimEnabled = true;
    private boolean useHive = true;
    private boolean lastA = false;
    private boolean lastB = false;

    private int telemetryCount = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        Scheduler.reset();
        telemetry = new MultipleTelemetry(
                telemetry, FtcDashboard.getInstance().getTelemetry());

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        vision = new LimelightVision(hardwareMap, redAlliance);
        turret = new Turret(hardwareMap);
        visionAim = new VisionTurretAimIvy(vision, turret);
        hiveAim = new HiveTurretAimIvy(vision, turret);
        applyActive();

        telemetry.addLine("Ivy Aim Test ready");
        telemetry.update();
    }

    @Override
    public void start() {
        vision.start();
        loopTimer.reset();

        schedule(parallel(
                // read -> measure runs in order (camera is read once per loop), then both
                // adjusts run alongside. Only the active aim acts.
                hiveAim.senseCommand(),
                visionAim.measureCommand(),
                hiveAim.adjustCommand(),
                visionAim.adjustCommand(),
                infinite(this::handleButtons),
                infinite(this::showTelemetry)
        ));
    }

    @Override
    public void loop() {
        Scheduler.execute();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        vision.stop();
    }

    /** Only the selected aim (and only while aiming is on) is allowed to move the turret. */
    private void applyActive() {
        hiveAim.setActive(aimEnabled && useHive);
        visionAim.setActive(aimEnabled && !useHive);
    }

    private void handleButtons() {
        if (gamepad1.dpad_left && !redAlliance) {
            redAlliance = true;
            vision.setAlliance(true);
        }
        if (gamepad1.dpad_right && redAlliance) {
            redAlliance = false;
            vision.setAlliance(false);
        }

        if (gamepad1.a && !lastA) {
            aimEnabled = !aimEnabled;
            applyActive();
        }
        lastA = gamepad1.a;

        if (gamepad1.b && !lastB) {
            useHive = !useHive;
            applyActive();
        }
        lastB = gamepad1.b;

        if (gamepad1.x) turret.center();

        if (!aimEnabled) {
            turret.nudge(-gamepad1.right_stick_x * 0.01);
        }
    }

    private void showTelemetry() {
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        // Telemetry is slow, so only send it every 8th loop.
        if (telemetryCount++ % 8 != 0) {
            return;
        }

        telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
        telemetry.addData("Auto Aim", aimEnabled ? "ON" : "OFF");
        telemetry.addData("Aim Mode", useHive ? "HIVE" : "VISION");
        telemetry.addData("Loop ms", "%.1f", loopMs);
        if (useHive) {
            hiveAim.addTelemetry(telemetry);
        } else {
            visionAim.addTelemetry(telemetry);
        }
        telemetry.addData("Valid Frame", vision.hasValidFrame());
        telemetry.addData("New Frame", vision.hasNewFrame());
        telemetry.addData("Alliance Tags", vision.hasAllianceTags());
        telemetry.addLine("DPAD L/R alliance | A aim | B vision/hive | X center");
        telemetry.update();
    }
}
