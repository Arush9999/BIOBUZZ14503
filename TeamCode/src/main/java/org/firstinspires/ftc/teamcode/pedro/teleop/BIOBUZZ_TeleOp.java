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
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_HYSTERESIS_STEP;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_ON_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_TARGET_STEP;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_TARGET_VELOCITY;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_REVERSE_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_SHOOT_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TURRET_CENTER;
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
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.GoalAlign;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Intake;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.LimelightVision;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Ps5DriverFeedback;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Transfer;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Turret;

import java.util.List;

/**
 * Shared competition teleop. Alliance is fixed by subclasses
 * ({@link BIOBUZZ_TeleOp_Red} / {@link BIOBUZZ_TeleOp_Blue}).
 *
 * Hold Y to rotate the chassis toward the active hive goal from odometry.
 * Goal side flips at Y={@code FIELD_MID_Y} (audience vs scoring).
 */
public abstract class BIOBUZZ_TeleOp extends OpMode {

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
    private final Ps5DriverFeedback ps5Feedback = new Ps5DriverFeedback();
    private List<LynxModule> hubs;

    private boolean lastShooterToggle = false;
    private boolean lastFlowerFlap = false;
    private boolean lastResetPose = false;
    private boolean lastTurretCenterA = false;
    private boolean lastTargetUp = false;
    private boolean lastTargetDown = false;
    private boolean lastHystLeft = false;
    private boolean lastHystRight = false;
    private boolean redAlliance;
    private boolean startNear = true;

    private boolean feeding = false;
    private double transferPower = 0.0;
    private boolean usingHandoff = false;
    private boolean aligningHeading = false;
    private double alignTargetHeadingDeg = Double.NaN;
    private double alignErrorDeg = Double.NaN;

    private long lastLoopNs = 0L;
    private long lastTelemetryMs = 0L;
    private double loopMs = 0.0;

    @Override
    public void init() {
        redAlliance = isRedAlliance();
        // Default goal face from teleop start Y (midline 72).
        startNear = (redAlliance ? RED_TELEOP_START_Y : BLUE_TELEOP_START_Y)
                < org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.FIELD_MID_Y;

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
            applyTeleopStartPose();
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

        telemetry.addLine("BIOBUZZ TELEOP " + (redAlliance ? "RED" : "BLUE") + " (PS5)");
        telemetry.addLine("Init: Dpad Up = audience goal | Down = scoring goal");
        telemetry.addLine("Shooter ON at play | Turret MANUAL (0.5 default)");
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
            applyTeleopStartPose();
        }
        if (gamepad1.dpad_down && startNear) {
            startNear = false;
            applyStartPoseConstants();
            applyTeleopStartPose();
        }
        showInitTelemetry();
    }

    private void showInitTelemetry() {
        telemetry.addData("Goal side", startNear ? "AUDIENCE" : "SCORING");
        telemetry.addData("Pose source", usingHandoff
                ? "AUTO HANDOFF (D-pad up/down to override)" : "TELEOP START (no recent auto)");
        telemetry.addData("Start pose", "%.2f, %.2f @ %.0f°",
                usingHandoff ? PoseStorage.x() : START_X,
                usingHandoff ? PoseStorage.y() : START_Y,
                usingHandoff ? PoseStorage.headingDeg() : START_HEADING_DEG);
        telemetry.addData("Turret @ start", "%.3f",
                turret != null ? turret.getPosition() : Double.NaN);
        telemetry.update();
    }

    @Override
    public void start() {
        shooter.setRunning(true);
        turret.setPosition(TURRET_CENTER);
        vision.start();
        schedule(parallel(
                infinite(this::updateManualTurret),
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

        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;
        aligningHeading = gamepad1.y;
        if (aligningHeading) {
            Pose pose = follower.pose();
            GoalAlign.applyActiveGoal(pose.y(), redAlliance);
            alignTargetHeadingDeg = GoalAlign.headingToGoalDeg(pose.x(), pose.y(), redAlliance);
            alignErrorDeg = GoalAlign.normalizeDeg(
                    alignTargetHeadingDeg - Math.toDegrees(pose.heading()));
            turn = GoalAlign.turnPower(pose.heading(), alignTargetHeadingDeg);
            // Face the goal with the shooter: turret centered on robot forward.
            turret.clearTrim();
            turret.setPosition(TURRET_CENTER);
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
            vision.update();
            showTelemetry();
        }
    }

    @Override
    public void stop() {
        Scheduler.reset();
        ps5Feedback.stop(gamepad1);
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

        boolean resetPose = gamepad1.back || gamepad1.share;
        if (resetPose && !lastResetPose) {
            applyCornerResetPose();
            ps5Feedback.onReset(gamepad1);
        }
        lastResetPose = resetPose;

        // Dpad U/D = target speed, L/R = hysteresis (play); init uses U/D for goal side
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;
        if (up && !lastTargetUp) {
            shooter.setTargetVelocity(shooter.getTargetVelocity() + SHOOTER_TARGET_STEP);
        }
        if (down && !lastTargetDown) {
            shooter.setTargetVelocity(Math.max(0, shooter.getTargetVelocity() - SHOOTER_TARGET_STEP));
        }
        if (right && !lastHystRight) {
            org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_HYSTERESIS +=
                    SHOOTER_HYSTERESIS_STEP;
        }
        if (left && !lastHystLeft) {
            org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_HYSTERESIS =
                    Math.max(0, SHOOTER_HYSTERESIS - SHOOTER_HYSTERESIS_STEP);
        }
        lastTargetUp = up;
        lastTargetDown = down;
        lastHystLeft = left;
        lastHystRight = right;
    }

    /** X/B nudge turret; A snaps back to center (0.5). Skipped while Y goal-align is held. */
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

        boolean centerA = gamepad1.a;
        if (centerA && !lastTurretCenterA) {
            turret.clearTrim();
            turret.setPosition(TURRET_CENTER);
        }
        lastTurretCenterA = centerA;
    }

    private void applyStartPoseConstants() {
        double sx = redAlliance ? RED_TELEOP_START_X : BLUE_TELEOP_START_X;
        double sy = redAlliance ? RED_TELEOP_START_Y : BLUE_TELEOP_START_Y;
        double sh = redAlliance ? RED_TELEOP_START_HEADING_DEG : BLUE_TELEOP_START_HEADING_DEG;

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

    private void applyTeleopStartPose() {
        usingHandoff = false;
        applyStartPoseConstants();
        follower.setPose(PoseFactory.degrees().of(START_X, START_Y, START_HEADING_DEG));
        if (turret != null) {
            turret.clearTrim();
            turret.setPosition(TURRET_CENTER);
        }
    }

    /** Back/Share: corner reset pose (not teleop start). */
    private void applyCornerResetPose() {
        usingHandoff = false;
        double x = redAlliance ? RED_TELEOP_RESET_X : BLUE_TELEOP_RESET_X;
        double y = redAlliance ? RED_TELEOP_RESET_Y : BLUE_TELEOP_RESET_Y;
        double h = redAlliance ? RED_TELEOP_RESET_HEADING_DEG : BLUE_TELEOP_RESET_HEADING_DEG;
        follower.setPose(PoseFactory.degrees().of(x, y, h));
        if (turret != null) {
            turret.clearTrim();
            turret.setPosition(TURRET_CENTER);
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
        telemetry.addData("Start", "%.1f, %.1f @ %.0f°  goal %s",
                START_X, START_Y, START_HEADING_DEG, startNear ? "AUDIENCE" : "SCORING");
        telemetry.addData("Shooter", shooterStatus());
        telemetry.addData("Speed / tgt", "%.0f / %.0f",
                shooter.getVelocity(), shooter.getTargetVelocity());
        telemetry.addData("Hysteresis ±", "%.0f", SHOOTER_HYSTERESIS);
        telemetry.addData("Power", "%.2f (%s)", shooter.getLastPower(), shooter.getMode());
        telemetry.addData("Transfer", "%.2f", transferPower);
        telemetry.addData("Turret", "MANUAL  pos %.3f  deg %.1f",
                turret.getPosition(), turret.getAimDegrees());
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
        vision.addTelemetry(telemetry);
        telemetry.update();
    }

    private void addControls() {
        telemetry.addLine("----- CONTROLS -----");
        telemetry.addLine("Sticks = drive | RT/LT = intake | RB = transfer | LB = flap");
        telemetry.addLine("Y hold = face goal (field Y=72 picks near/far) | turret centers");
        telemetry.addLine("Start = shooter | A = turret 0.5 | X/B = turret nudge");
        telemetry.addLine("Share/Back = corner reset (PS5 LED blinks blue)");
        telemetry.addLine("Y = green LED | intake = rumble");
        telemetry.addLine("Dpad U/D = target speed | Dpad L/R = hysteresis");
    }
}
