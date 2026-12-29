package org.firstinspires.ftc.teamcode.pedro.teleop;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_GOAL_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_TELEOP_RESET_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_TELEOP_RESET_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_TELEOP_RESET_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_TELEOP_START_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_TELEOP_START_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_TELEOP_START_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_GOAL_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_TELEOP_RESET_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_TELEOP_RESET_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_TELEOP_RESET_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_TELEOP_START_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_TELEOP_START_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_TELEOP_START_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_BURST_OFFSET;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_HYSTERESIS;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_ON_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_TARGET_VELOCITY;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_REVERSE_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_SHOOT_POWER;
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
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.ArducamCameraAim;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.ArducamVision;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Drivetrain;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.FlowerFlap;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.GoalAlign;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Intake;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Ps5DriverFeedback;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Transfer;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Turret;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.VisionOdometryFusion;

import java.util.List;

public abstract class BIOBUZZ_TeleOp extends OpMode {

    private static final long TELEMETRY_INTERVAL_MS = 100;

    protected abstract boolean isRedAlliance();

    /** Tests pick Red/Blue with D-pad during init. Main teleop subclasses lock alliance. */
    protected boolean selectAllianceInInit() {
        return false;
    }

    /** Turret auto-aim from the current pose. BIOBUZZ uses Kalman-fused pose. */
    protected boolean useTurretOdometryAim() {
        return false;
    }

    /** Turret camera auto-aim (CameraAimTest only). */
    protected boolean useTurretCameraAim() {
        return false;
    }

    /** Pedro + Arducam Kalman pose fusion. */
    protected boolean usePoseKalman() {
        return false;
    }

    /** Start at corner reset pose instead of teleop start. */
    protected boolean startAtResetPose() {
        return false;
    }

    private Follower follower;
    private Drivetrain drive;
    private Intake intake;
    private Transfer transfer;
    private FlowerFlap flowerFlap;
    private Shooter shooter;
    private Turret turret;
    private ArducamVision vision;
    private ArducamCameraAim cameraAim;
    private VisionOdometryFusion poseFusion;
    private final Ps5DriverFeedback ps5Feedback = new Ps5DriverFeedback();
    private List<LynxModule> hubs;

    private boolean lastShooterToggle = false;
    private boolean lastFlowerFlap = false;
    private boolean lastResetPose = false;
    private boolean redAlliance;
    private boolean startNear = true;

    private boolean feeding = false;
    private double transferPower = 0.0;
    private boolean aligningHeading = false;
    /** True while A is held and the turret is parked at 0.65. */
    private boolean turretHoldForward = false;
    private boolean lastAudienceSide = true;
    private boolean hiveChanged = false;
    private double alignTargetHeadingDeg = Double.NaN;
    private double alignErrorDeg = Double.NaN;

    private long lastLoopNs = 0L;
    private long lastTelemetryMs = 0L;
    private double loopMs = 0.0;

    @Override
    public void init() {
        redAlliance = isRedAlliance();
        startNear = defaultStartNear();

        Scheduler.reset();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(100);

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        follower = Constants.create(hardwareMap);
        applyStartPoseConstants();
        applyTeleopStartPose();

        drive = new Drivetrain(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        flowerFlap = new FlowerFlap(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
        resetTurretForward();
        if (useTurretCameraAim() || usePoseKalman()) {
            try {
                vision = new ArducamVision(hardwareMap, redAlliance);
                if (useTurretCameraAim()) {
                    cameraAim = new ArducamCameraAim(vision, turret);
                }
                if (usePoseKalman()) {
                    poseFusion = new VisionOdometryFusion(vision, follower, turret);
                }
                FtcDashboard.getInstance().startCameraStream(vision.getVisionPortal(), 0);
            } catch (RuntimeException e) {
                vision = null;
                cameraAim = null;
                poseFusion = null;
                telemetry.addData("Arducam", "FAILED: %s", e.getMessage());
            }
        }

        telemetry.addLine(opModeTitle());
        if (selectAllianceInInit()) {
            telemetry.addLine("Init: D-pad Left = BLUE | Right = RED");
        }
        telemetry.addLine("Init: Dpad Up = audience goal | Down = scoring goal");
        if (useTurretCameraAim()) {
            telemetry.addLine(cameraAim != null
                    ? "Shooter ON at play | Turret CAMERA AIM (hold A = 0.65)"
                    : "Shooter ON at play | Turret MANUAL (camera failed)");
        } else if (usePoseKalman()) {
            telemetry.addLine(poseFusion != null
                    ? "Shooter ON at play | Kalman pose + auto aim (hold A = 0.65)"
                    : "Shooter ON at play | ODO AIM (camera failed, no fusion)");
        } else if (useTurretOdometryAim()) {
            telemetry.addLine("Shooter ON at play | Turret ODO AIM (hold A = 0.65)");
        } else {
            telemetry.addLine("Shooter ON at play | Turret MANUAL (0.65 forward)");
        }
        addControls();
        telemetry.addData("Bang-bang", "tgt %.0f  hyst ±%.0f  on %.2f  burst %.0f  feed %.2f",
                SHOOTER_TARGET_VELOCITY, SHOOTER_HYSTERESIS, SHOOTER_ON_POWER,
                SHOOTER_BURST_OFFSET, TRANSFER_SHOOT_POWER);
        showInitTelemetry();
    }

    @Override
    public void init_loop() {
        if (selectAllianceInInit()) {
            handleAllianceSelect();
        }
        if (gamepad1.dpad_up && !startNear) {
            startNear = true;
            applyStartPoseConstants();
            applyTeleopStartPose();
        }
        if (gamepad1.dpad_down && startNear) {
            startNear = false;
            applyStartPoseConstants();
            applyTeleopStartPose();
        }
        if (vision != null) {
            vision.update();
        }
        showInitTelemetry();
    }

    private void handleAllianceSelect() {
        boolean wantRed = redAlliance;
        if (gamepad1.dpad_left) {
            wantRed = false;
        } else if (gamepad1.dpad_right) {
            wantRed = true;
        }
        if (wantRed == redAlliance) {
            return;
        }
        redAlliance = wantRed;
        startNear = defaultStartNear();
        applyTeleopStartPose();
        if (vision != null) {
            vision.setRedAlliance(redAlliance);
        }
    }

    private void showInitTelemetry() {
        telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
        if (selectAllianceInInit()) {
            telemetry.addLine("D-pad Left = BLUE | Right = RED");
        }
        telemetry.addData("Goal side", startNear ? "AUDIENCE" : "SCORING");
        telemetry.addData("Pose source", startAtResetPose() ? "RESET START" : "TELEOP START");
        telemetry.addData("Start pose", "%.2f, %.2f @ %.0f°",
                START_X, START_Y, START_HEADING_DEG);
        telemetry.addData("Turret @ start", "%.3f",
                turret != null ? turret.getPosition() : Double.NaN);
        if (vision != null) {
            vision.addTelemetry(telemetry);
        }
        telemetry.update();
    }

    @Override
    public void start() {
        shooter.setRunning(true);
        if (useTurretCameraAim() && cameraAim != null) {
            turretHoldForward = false;
            vision.start();
            cameraAim.reset();
            cameraAim.setActive(true);
        } else if (useTurretOdometryAim() || usePoseKalman()) {
            turretHoldForward = false;
            if (vision != null) {
                vision.start();
            }
            if (poseFusion != null) {
                poseFusion.resetToOdometry();
            }
        } else {
            resetTurretForward();
        }
        schedule(parallel(
                infinite(this::updateTurret),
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

        follower.update();
        updateActiveHive();
        if (vision != null) {
            vision.update();
        }
        if (poseFusion != null) {
            poseFusion.update();
        }

        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;
        aligningHeading = gamepad1.y;
        if (aligningHeading) {
            Pose pose = follower.pose();
            alignTargetHeadingDeg = GoalAlign.headingToGoalDeg(pose.x(), pose.y(), redAlliance);
            alignErrorDeg = GoalAlign.normalizeDeg(
                    alignTargetHeadingDeg - Math.toDegrees(pose.heading()));
            turn = GoalAlign.turnPower(pose.heading(), alignTargetHeadingDeg);
        } else {
            alignTargetHeadingDeg = Double.NaN;
            alignErrorDeg = Double.NaN;
        }
        drive.drive(forward, strafe, turn, !aligningHeading);

        intake.run(gamepad1.right_trigger, gamepad1.left_trigger);
        updateFeed();
        ps5Feedback.update(
                gamepad1,
                aligningHeading,
                intake.isActive(gamepad1.right_trigger, gamepad1.left_trigger));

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
        ps5Feedback.stop(gamepad1);
        if (vision != null) {
            FtcDashboard.getInstance().stopCameraStream();
            vision.close();
        }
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

        boolean resetPose = gamepad1.share;
        if (resetPose && !lastResetPose) {
            applyCornerResetPose();
            if (useTurretOdometryAim() || useTurretCameraAim() || usePoseKalman()) {
                turretHoldForward = false;
                if (cameraAim != null) {
                    cameraAim.reset();
                    cameraAim.setActive(true);
                }
                if (poseFusion != null) {
                    poseFusion.resetToOdometry();
                }
            }
            ps5Feedback.onReset(gamepad1);
        }
        lastResetPose = resetPose;
    }

    private void updateTurret() {
        if (useTurretCameraAim()) {
            updateCameraTurretAim();
        } else if (useTurretOdometryAim()) {
            updateOdometryTurretAim();
        } else {
            updateManualTurret();
        }
    }

    private void updateManualTurret() {
        if (aligningHeading) {
            return;
        }
        if (gamepad1.x) {
            turret.nudge(-TURRET_STEP);
        }
        if (gamepad1.b) {
            turret.nudge(TURRET_STEP);
        }

        if (gamepad1.a) {
            turret.holdForward();
        }
    }

    private void updateActiveHive() {
        Pose pose = follower.pose();
        boolean audienceSide = GoalAlign.isAudienceSide(pose.y());
        hiveChanged = audienceSide != lastAudienceSide;
        lastAudienceSide = audienceSide;
        GoalAlign.applyActiveGoal(pose.y(), redAlliance);
    }

    private void updateOdometryTurretAim() {
        if (gamepad1.a) {
            turretHoldForward = true;
            turret.holdForward();
            hiveChanged = false;
            return;
        }
        turretHoldForward = false;

        if (gamepad1.x) {
            turret.nudge(-TURRET_STEP);
            hiveChanged = false;
            return;
        }
        if (gamepad1.b) {
            turret.nudge(TURRET_STEP);
            hiveChanged = false;
            return;
        }

        turret.aimAt(
                follower,
                org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.GOAL_X,
                org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.GOAL_Y,
                hiveChanged);
        hiveChanged = false;
    }

    private void updateCameraTurretAim() {
        if (gamepad1.a) {
            turretHoldForward = true;
            turret.holdForward();
            if (cameraAim != null) {
                cameraAim.setActive(false);
            }
            hiveChanged = false;
            return;
        }
        if (turretHoldForward && cameraAim != null) {
            cameraAim.reset();
            cameraAim.setActive(true);
        }
        turretHoldForward = false;

        if (cameraAim == null) {
            turret.holdForward();
            hiveChanged = false;
            return;
        }

        if (gamepad1.x) {
            turret.nudge(-TURRET_STEP);
            hiveChanged = false;
            return;
        }
        if (gamepad1.b) {
            turret.nudge(TURRET_STEP);
            hiveChanged = false;
            return;
        }

        if (hiveChanged && cameraAim != null) {
            cameraAim.resetCellLock();
        }
        cameraAim.adjust();
        hiveChanged = false;
    }

    private boolean defaultStartNear() {
        double y = startAtResetPose()
                ? (redAlliance ? RED_TELEOP_RESET_Y : BLUE_TELEOP_RESET_Y)
                : (redAlliance ? RED_TELEOP_START_Y : BLUE_TELEOP_START_Y);
        return y < org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.FIELD_MID_Y;
    }

    private void applyStartPoseConstants() {
        double sx;
        double sy;
        double sh;
        if (startAtResetPose()) {
            sx = redAlliance ? RED_TELEOP_RESET_X : BLUE_TELEOP_RESET_X;
            sy = redAlliance ? RED_TELEOP_RESET_Y : BLUE_TELEOP_RESET_Y;
            sh = redAlliance ? RED_TELEOP_RESET_HEADING_DEG : BLUE_TELEOP_RESET_HEADING_DEG;
        } else {
            sx = redAlliance ? RED_TELEOP_START_X : BLUE_TELEOP_START_X;
            sy = redAlliance ? RED_TELEOP_START_Y : BLUE_TELEOP_START_Y;
            sh = redAlliance ? RED_TELEOP_START_HEADING_DEG : BLUE_TELEOP_START_HEADING_DEG;
        }

        double goalY = startNear
                ? org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.AUDIENCE_GOAL_Y
                : org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SCORING_GOAL_Y;
        org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.GOAL_X =
                redAlliance ? RED_GOAL_X : BLUE_GOAL_X;
        org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.GOAL_Y = goalY;
        org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_X = sx;
        org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_Y = sy;
        org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_HEADING_DEG = sh;
    }

    private void applyTeleopStartPose() {
        applyStartPoseConstants();
        follower.setPose(PoseFactory.degrees().of(START_X, START_Y, START_HEADING_DEG));
        lastAudienceSide = GoalAlign.isAudienceSide(START_Y);
        hiveChanged = false;
        GoalAlign.applyActiveGoal(START_Y, redAlliance);
        if (turret != null) {
            resetTurretForward();
        }
    }

    private void applyCornerResetPose() {
        double x = redAlliance ? RED_TELEOP_RESET_X : BLUE_TELEOP_RESET_X;
        double y = redAlliance ? RED_TELEOP_RESET_Y : BLUE_TELEOP_RESET_Y;
        double h = redAlliance ? RED_TELEOP_RESET_HEADING_DEG : BLUE_TELEOP_RESET_HEADING_DEG;
        follower.setPose(PoseFactory.degrees().of(x, y, h));
        lastAudienceSide = GoalAlign.isAudienceSide(y);
        hiveChanged = false;
        GoalAlign.applyActiveGoal(y, redAlliance);
        if (turret != null) {
            resetTurretForward();
        }
    }

    private void resetTurretForward() {
        turretHoldForward = true;
        turret.holdForward();
    }

    private String opModeTitle() {
        String alliance = redAlliance ? "RED" : "BLUE";
        String color = redAlliance ? "Red" : "Blue";
        if (useTurretCameraAim()) {
            return selectAllianceInInit() ? "Camera_Aim_Test" : "Camera_Aim_Test_" + color;
        }
        if (usePoseKalman() && startAtResetPose()) {
            return selectAllianceInInit() ? "Kalman_Filter_Test" : "Kalman_Filter_Test_" + color;
        }
        if (useTurretOdometryAim() && startAtResetPose() && !usePoseKalman()) {
            return selectAllianceInInit() ? "Odometry_Aim_Test" : "Odometry_Aim_Test_" + color;
        }
        return "BIOBUZZ TELEOP " + alliance + " (PS5)";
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
        telemetry.addData("Start", "%.1f, %.1f @ %.0f°  goal %s",
                START_X, START_Y, START_HEADING_DEG, startNear ? "AUDIENCE" : "SCORING");
        telemetry.addData("Shooter", shooterStatus());
        telemetry.addData("Speed / tgt", "%.0f / %.0f",
                shooter.getVelocity(), shooter.getTargetVelocity());
        telemetry.addData("Hysteresis ±", "%.0f", SHOOTER_HYSTERESIS);
        telemetry.addData("Power", "%.2f (%s)", shooter.getLastPower(), shooter.getMode());
        telemetry.addData("Transfer", "%.2f", transferPower);
        if (useTurretCameraAim()) {
            telemetry.addData("Turret", "%s  pos %.3f  deg %.1f%s",
                    turretHoldForward ? "FORWARD 0.65" : "CAMERA AIM",
                    turret.getPosition(), turret.getAimDegrees(),
                    turret.isAimLimited() ? "  LIMITED" : "");
            if (cameraAim != null) {
                cameraAim.addTelemetry(telemetry);
            }
            if (vision != null) {
                vision.addTelemetry(telemetry);
            } else {
                telemetry.addLine("Arducam unavailable — turret stays manual");
            }
        } else if (useTurretOdometryAim()) {
            telemetry.addData("Turret", "%s  pos %.3f  deg %.1f%s",
                    turretHoldForward ? "FORWARD 0.65" : (usePoseKalman() ? "KALMAN AIM" : "ODO AIM"),
                    turret.getPosition(), turret.getAimDegrees(),
                    turret.isAimLimited() ? "  LIMITED" : "");
            if (poseFusion != null) {
                poseFusion.addTelemetry(telemetry);
            }
            if (vision != null) {
                vision.addTelemetry(telemetry);
            }
        } else {
            telemetry.addData("Turret", "MANUAL  pos %.3f  deg %.1f",
                    turret.getPosition(), turret.getAimDegrees());
        }
        telemetry.addData("Pose", "%.1f, %.1f @ %.0f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Goal", "%.1f, %.1f (%s)",
                org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.GOAL_X,
                org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.GOAL_Y,
                GoalAlign.isAudienceSide(pose.y()) ? "AUDIENCE" : "SCORING");
        if (aligningHeading) {
            telemetry.addData("Align", "ON  tgt %.0f°  err %.1f°",
                    alignTargetHeadingDeg, alignErrorDeg);
        } else {
            telemetry.addData("Align", "OFF (hold Y)");
        }
        telemetry.update();
    }

    private void addControls() {
        telemetry.addLine("----- CONTROLS -----");
        telemetry.addLine("Sticks = drive | RT/LT = intake | RB = transfer | LB = flap");
        telemetry.addLine("Y hold = auto align robot to goal (field Y=72 picks near/far)");
        telemetry.addLine("Hold A = turret 0.65 | release A = auto aim | X/B = nudge");
        telemetry.addLine("Share = corner pose reset (PS5 LED blinks blue)");
        if (usePoseKalman() || useTurretCameraAim()) {
            telemetry.addLine("Camera: Webcam 1 or Arducam | DS Camera Stream");
        }
        telemetry.addLine("Start = shooter");
        telemetry.addLine("Y = green LED | intake = rumble");
        telemetry.addLine("Init Dpad U/D = audience / scoring start");
        if (selectAllianceInInit()) {
            telemetry.addLine("Init D-pad L/R = Blue / Red alliance");
        }
    }
}
