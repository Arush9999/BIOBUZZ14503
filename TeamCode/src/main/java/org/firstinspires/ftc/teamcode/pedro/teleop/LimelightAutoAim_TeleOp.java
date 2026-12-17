package org.firstinspires.ftc.teamcode.pedro.teleop;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_GOAL_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_START_OFFSET_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_GOAL_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_START_FAR_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_START_FAR_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_START_FAR_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_START_NEAR_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_START_NEAR_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_START_NEAR_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_BURST_OFFSET;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_HYSTERESIS;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_ON_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_TARGET_VELOCITY;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_REVERSE_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_SHOOT_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TURRET_CENTER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TURRET_MAX;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TURRET_MIN;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TURRET_STEP;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.misc.Constants;
import org.firstinspires.ftc.teamcode.pedro.misc.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Drivetrain;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.FlowerFlap;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Intake;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.LimelightCameraAim;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.LimelightVision;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Transfer;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Turret;

import java.util.List;

/**
 * Limelight-only hive auto-aim teleop (no odometry aiming).
 * Alliance fixed by {@link LimelightAutoAim_TeleOp_Red} / {@link LimelightAutoAim_TeleOp_Blue}.
 *
 * Y toggles CAMERA auto-aim ↔ forward (0.5). A/X/B presets; Dpad L/R nudge.
 * Drive/intake applied before Pinpoint/Limelight so sticks stay responsive.
 */
public abstract class LimelightAutoAim_TeleOp extends OpMode {

    private static final long TELEMETRY_INTERVAL_MS = 100;

    protected abstract boolean isRedAlliance();

    private Follower follower;
    private Drivetrain drive;
    private Intake intake;
    private Transfer transfer;
    private FlowerFlap flowerFlap;
    private Shooter shooter;
    private Turret turret;
    private LimelightVision vision;
    private LimelightCameraAim cameraAim;
    private List<LynxModule> hubs;

    private boolean lastShooterToggle = false;
    private boolean lastFlowerFlap = false;
    private boolean lastResetPose = false;
    private boolean lastAutoAimToggle = false;
    private boolean lastTurretA = false;
    private boolean lastTurretX = false;
    private boolean lastTurretB = false;
    private boolean redAlliance;
    private boolean startNear = true;
    private boolean autoAim = true;
    private boolean manualTurret = false;

    private boolean feeding = false;
    private double transferPower = 0.0;
    private boolean usingHandoff = false;

    private long lastLoopNs = 0L;
    private long lastTelemetryMs = 0L;
    private double loopMs = 0.0;

    @Override
    public void init() {
        redAlliance = isRedAlliance();

        Scheduler.reset();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(100);

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        follower = Constants.create(hardwareMap);
        applyStartPoseConstants();
        if (PoseStorage.isFreshFor(redAlliance)) {
            applyHandoffPose();
        } else {
            resetStartPose();
        }

        drive = new Drivetrain(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        flowerFlap = new FlowerFlap(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
        turret.clearTrim();
        turret.setPosition(TURRET_CENTER);

        vision = new LimelightVision(hardwareMap, redAlliance);
        cameraAim = new LimelightCameraAim(vision, turret);
        applyAim();

        telemetry.addLine("LIMELIGHT AUTOAIM " + (redAlliance ? "RED" : "BLUE") + " (PS5)");
        telemetry.addLine("Init: Dpad Up = near (60,8@90) | Down = far (84,136@270)");
        telemetry.addLine("Shooter ON at play | Turret starts in CAMERA AUTO AIM");
        addControls();
        telemetry.addData("Bang-bang", "tgt %.0f  hyst ±%.0f  on %.2f  burst %.0f  feed %.2f",
                SHOOTER_TARGET_VELOCITY, SHOOTER_HYSTERESIS, SHOOTER_ON_POWER,
                SHOOTER_BURST_OFFSET, TRANSFER_SHOOT_POWER);
        showInitTelemetry();
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_up && !startNear) {
            startNear = true;
            applyStartPoseConstants();
            resetStartPose();
        }
        if (gamepad1.dpad_down && startNear) {
            startNear = false;
            applyStartPoseConstants();
            resetStartPose();
        }
        showInitTelemetry();
    }

    private void showInitTelemetry() {
        telemetry.addData("Start side", startNear ? "NEAR" : "FAR");
        telemetry.addData("Pose source", usingHandoff
                ? "AUTO HANDOFF (D-pad up/down to override)" : "START CONSTANTS (no recent auto)");
        telemetry.addData("Start pose", "%.0f, %.0f @ %.0f°",
                usingHandoff ? PoseStorage.x() : START_X,
                usingHandoff ? PoseStorage.y() : START_Y,
                usingHandoff ? PoseStorage.headingDeg() : START_HEADING_DEG);
        telemetry.addData("Turret @ start", "%.3f",
                turret != null ? turret.getPosition() : Double.NaN);
        telemetry.update();
    }

    private void applyAim() {
        cameraAim.setActive(autoAim);
    }

    @Override
    public void start() {
        shooter.setRunning(true);
        vision.start();
        // Drive / intake / feed run first in loop(); Ivy handles aim + buttons.
        schedule(parallel(
                cameraAim.adjustCommand(),
                infinite(this::updateTurretAim),
                infinite(this::handleButtons)
        ));
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }

        long nowNs = System.nanoTime();
        if (lastLoopNs != 0L) {
            loopMs = (nowNs - lastLoopNs) / 1.0e6;
        }
        lastLoopNs = nowNs;

        // Control I/O first — do not wait on Pinpoint / Limelight.
        drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        intake.run(gamepad1.right_trigger, gamepad1.left_trigger);
        updateFeed();

        follower.update();
        vision.update();
        shooter.update();
        Scheduler.execute();

        long nowMs = System.currentTimeMillis();
        if (nowMs - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
            lastTelemetryMs = nowMs;
            showTelemetry();
        }
    }

    @Override
    public void stop() {
        Scheduler.reset();
        vision.stop();
        intake.stop();
        transfer.stop();
        shooter.stop();
        drive.stop();
    }

    private void updateFeed() {
        boolean intakeActive = intake.isActive(gamepad1.right_trigger, gamepad1.left_trigger);
        feeding = gamepad1.right_bumper;

        shooter.setFeeding(feeding && shooter.isRunning());

        if (feeding) {
            transferPower = TRANSFER_SHOOT_POWER;
        } else if (intakeActive) {
            transferPower = -TRANSFER_REVERSE_POWER;
        } else {
            transferPower = 0.0;
        }
        transfer.setPower(transferPower);
    }

    private void handleButtons() {
        boolean shooterToggle = gamepad1.start || gamepad1.options;
        if (shooterToggle && !lastShooterToggle) {
            shooter.toggle();
        }
        lastShooterToggle = shooterToggle;

        boolean flowerToggle = gamepad1.left_bumper;
        if (flowerToggle && !lastFlowerFlap) {
            flowerFlap.toggle();
        }
        lastFlowerFlap = flowerToggle;

        if (gamepad1.y && !lastAutoAimToggle) {
            autoAim = !autoAim;
            manualTurret = false;
            turret.clearTrim();
            if (!autoAim) {
                turret.holdForward();
            } else {
                cameraAim.reset();
            }
            applyAim();
        }
        lastAutoAimToggle = gamepad1.y;

        if (gamepad1.a && !lastTurretA) {
            setManualTurret(TURRET_CENTER);
        }
        if (gamepad1.x && !lastTurretX) {
            setManualTurret(TURRET_MIN);
        }
        if (gamepad1.b && !lastTurretB) {
            setManualTurret(TURRET_MAX);
        }
        lastTurretA = gamepad1.a;
        lastTurretX = gamepad1.x;
        lastTurretB = gamepad1.b;

        boolean resetPose = gamepad1.back || gamepad1.share;
        if (resetPose && !lastResetPose) {
            resetStartPose();
            turret.clearTrim();
            cameraAim.reset();
        }
        lastResetPose = resetPose;
    }

    private void setManualTurret(double position) {
        autoAim = false;
        manualTurret = true;
        applyAim();
        turret.clearTrim();
        turret.setPosition(position);
    }

    private void updateTurretAim() {
        if (gamepad1.dpad_right || gamepad1.dpad_left) {
            if (autoAim) {
                autoAim = false;
                applyAim();
                turret.clearTrim();
            }
            manualTurret = true;
            if (gamepad1.dpad_right) {
                turret.nudge(TURRET_STEP);
            }
            if (gamepad1.dpad_left) {
                turret.nudge(-TURRET_STEP);
            }
            return;
        }

        if (!autoAim && !manualTurret) {
            turret.holdForward();
        }
    }

    private void applyStartPoseConstants() {
        double sx = startNear ? RED_START_NEAR_X : RED_START_FAR_X;
        double sy = startNear ? RED_START_NEAR_Y : RED_START_FAR_Y;
        double sh = startNear ? RED_START_NEAR_HEADING_DEG : RED_START_FAR_HEADING_DEG;
        if (!redAlliance) {
            sx += BLUE_START_OFFSET_X;
        }

        double goalY = startNear
                ? org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.AUDIENCE_GOAL_Y
                : org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SCORING_GOAL_Y;
        org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.GOAL_X =
                redAlliance ? RED_GOAL_X : BLUE_GOAL_X;
        org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.GOAL_Y = goalY;
        org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_GOAL_Y = goalY;
        org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_GOAL_Y = goalY;
        org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_X = sx;
        org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_Y = sy;
        org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_HEADING_DEG = sh;
    }

    private void applyHandoffPose() {
        follower.setPose(PoseFactory.degrees().of(
                PoseStorage.x(), PoseStorage.y(), PoseStorage.headingDeg()));
        usingHandoff = true;
        if (!redAlliance) {
            org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.GOAL_X =
                    144.0 - RED_GOAL_X;
            org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.GOAL_Y =
                    144.0 - org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_GOAL_Y;
        }
    }

    private void resetStartPose() {
        usingHandoff = false;
        applyStartPoseConstants();
        follower.setPose(PoseFactory.degrees().of(START_X, START_Y, START_HEADING_DEG));
        if (turret != null) {
            turret.clearTrim();
            turret.setPosition(TURRET_CENTER);
        }
        if (cameraAim != null) {
            cameraAim.reset();
        }
    }

    private String shooterStatus() {
        if (!shooter.isRunning()) {
            return "OFF";
        }
        if (feeding) {
            return "FEEDING";
        }
        return shooter.atSpeed() ? "READY" : "SPINNING UP";
    }

    private void showTelemetry() {
        Pose pose = follower.pose();

        telemetry.addData("Loop ms", "%.1f", loopMs);
        telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
        telemetry.addData("Start", "%s  %.0f, %.0f @ %.0f°",
                startNear ? "NEAR" : "FAR", START_X, START_Y, START_HEADING_DEG);
        telemetry.addData("Shooter", shooterStatus());
        telemetry.addData("Speed / tgt", "%.0f / %.0f",
                shooter.getVelocity(), shooter.getTargetVelocity());
        telemetry.addData("Power", "%.2f (%s)", shooter.getLastPower(), shooter.getMode());
        telemetry.addData("Transfer", "%.2f", transferPower);
        telemetry.addData("Turret", "%s  pos %.3f",
                autoAim ? "AUTO" : "MANUAL", turret.getPosition());
        telemetry.addData("Pose", "%.1f, %.1f @ %.0f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        cameraAim.addTelemetry(telemetry);
        telemetry.update();
    }

    private void addControls() {
        telemetry.addLine("----- CONTROLS -----");
        telemetry.addLine("Sticks = drive | RT/LT = intake | RB = transfer | LB = flap");
        telemetry.addLine("Start = shooter | Y = camera auto aim");
        telemetry.addLine("A = 0.5 | X = 0.2 | B = 0.8 | Dpad L/R = nudge");
        telemetry.addLine("Share = reset start pose");
    }
}
