package org.firstinspires.ftc.teamcode.pedro.teleop.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.misc.Constants;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.ArducamVision;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.DistanceRegression;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Drivetrain;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.FlowerFlap;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.GoalAlign;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Intake;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Transfer;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Turret;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.VisionOdometryFusion;

import java.util.List;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.AUDIENCE_GOAL_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_GOAL_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_TELEOP_RESET_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_TELEOP_RESET_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_TELEOP_RESET_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_TELEOP_START_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_TELEOP_START_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.BLUE_TELEOP_START_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.FIELD_MID_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.GOAL_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.GOAL_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_GOAL_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_TELEOP_RESET_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_TELEOP_RESET_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_TELEOP_RESET_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_TELEOP_START_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_TELEOP_START_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.RED_TELEOP_START_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SCORING_GOAL_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_REVERSE_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_SHOOT_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TURRET_STEP;

/**
 * Distance regression tuner using camera, odometry, and Kalman fused pose.
 *
 * Drive to several distances, spin the shooter, shoot, and record a sample
 * when the shot looks right. Telemetry prints linear and quadratic fits.
 *
 * Gamepad 1 (PS5):
 *   Left stick / right stick X  — drive / turn
 *   Hold Y                      — auto-align robot to the goal
 *   Hold A                      — park turret at 0.65; release resumes aim
 *   X / B                       — turret nudge
 *   Start / Options             — shooter on / off
 *   Share / Create              — reset corner pose + Kalman + 1530 baseline
 *   D-pad Up / Down             — shooter target ± VELOCITY_STEP from 1530
 *   D-pad Right                 — record (distance, target velocity)
 *   D-pad Left                  — undo last sample
 *   RT / LT                     — intake
 *   RB                          — transfer / shoot
 *   LB                          — flap toggle
 *
 * Init: D-pad Left = Blue, Right = Red.
 * Init: D-pad Up = audience face, Down = scoring face.
 * FTC Dashboard can change VELOCITY_STEP and RECORD_SOURCE
 * (0 Kalman, 1 odometry, 2 camera range).
 */
@Config
@TeleOp(name = "Distance_Regression_Tuner", group = "Testing")
public class Distance_Regression_Tuner extends OpMode {

    public static double BASELINE_VELOCITY = 1530.0;
    public static double VELOCITY_STEP = 10.0;
    public static double MIN_VELOCITY = 800.0;
    public static double MAX_VELOCITY = 2200.0;
    /** 0 = Kalman fused pose distance, 1 = odometry, 2 = camera tag range. */
    public static int RECORD_SOURCE = 0;

    private static final int MAX_SAMPLES = 24;
    private static final long TELEMETRY_INTERVAL_MS = 100;

    private boolean redAlliance;
    private boolean startNear = true;
    private Follower follower;
    private Drivetrain drive;
    private Intake intake;
    private Transfer transfer;
    private FlowerFlap flowerFlap;
    private Shooter shooter;
    private Turret turret;
    private ArducamVision vision;
    private VisionOdometryFusion poseFusion;
    private List<LynxModule> hubs;

    private final double[] sampleDist = new double[MAX_SAMPLES];
    private final double[] sampleVel = new double[MAX_SAMPLES];
    private int sampleCount = 0;

    private double lastOdoDist = Double.NaN;
    private double lastCamDist = Double.NaN;
    private double lastKfDist = Double.NaN;

    private boolean lastShooterToggle;
    private boolean lastFlowerFlap;
    private boolean lastResetPose;
    private boolean lastDpadUp;
    private boolean lastDpadDown;
    private boolean lastDpadLeft;
    private boolean lastDpadRight;
    private boolean lastAudienceSide = true;
    private boolean hiveChanged;
    private boolean turretHoldForward = true;
    private boolean feeding;

    private long lastTelemetryMs;
    private String statusLine = "READY";

    @Override
    public void init() {
        redAlliance = true;
        Scheduler.reset();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(100);

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        follower = Constants.create(hardwareMap);
        drive = new Drivetrain(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        flowerFlap = new FlowerFlap(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);

        startNear = defaultStartNear();
        applyStartPose();
        resetTurretForward();

        try {
            vision = new ArducamVision(hardwareMap, redAlliance);
            poseFusion = new VisionOdometryFusion(vision, follower, turret);
            FtcDashboard.getInstance().startCameraStream(vision.getVisionPortal(), 0);
        } catch (RuntimeException e) {
            vision = null;
            poseFusion = null;
            telemetry.addData("Arducam", "FAILED: %s", e.getMessage());
        }

        intake.stop();
        transfer.stop();
        flowerFlap.up();
        shooter.stop();
        shooter.setTargetVelocity(BASELINE_VELOCITY);

        telemetry.addLine(title());
        telemetry.addLine("Init: D-pad Left = BLUE | Right = RED");
        telemetry.addLine("Init: D-pad Up = audience | Down = scoring");
        telemetry.addLine("Baseline 1530 | D-pad U/D vel | R record | L undo");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        handleAllianceSelect();
        if (gamepad1.dpad_up && !startNear) {
            startNear = true;
            applyStartPose();
        }
        if (gamepad1.dpad_down && startNear) {
            startNear = false;
            applyStartPose();
        }
        if (vision != null) {
            vision.update();
        }
        telemetry.addLine(title());
        telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
        telemetry.addLine("D-pad Left = BLUE | Right = RED");
        telemetry.addData("Hive face", startNear ? "AUDIENCE" : "SCORING");
        telemetry.addData("Camera", vision != null ? "OK" : "NOT FOUND");
        telemetry.addData("Baseline vel", "%.0f", BASELINE_VELOCITY);
        telemetry.addData("Start pose", "%.2f, %.2f @ %.0f°",
                START_X, START_Y, START_HEADING_DEG);
        if (vision != null) {
            vision.addTelemetry(telemetry);
        }
        telemetry.update();
    }

    @Override
    public void start() {
        applyStartPose();
        shooter.setTargetVelocity(BASELINE_VELOCITY);
        shooter.setRunning(true);
        turretHoldForward = false;
        if (vision != null) {
            vision.start();
        }
        if (poseFusion != null) {
            poseFusion.resetToOdometry();
        }
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }

        handleButtons();

        follower.update();
        lastOdoDist = hypotToGoal(follower.pose().x(), follower.pose().y());
        updateActiveHive();

        if (vision != null) {
            vision.update();
            lastCamDist = vision.averageTagRangeInches();
        }
        if (poseFusion != null) {
            poseFusion.update();
        }
        lastKfDist = hypotToGoal(follower.pose().x(), follower.pose().y());

        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;
        boolean aligning = gamepad1.y;
        if (aligning) {
            Pose pose = follower.pose();
            turn = GoalAlign.turnPower(
                    pose.heading(),
                    GoalAlign.headingToGoalDeg(pose.x(), pose.y(), redAlliance));
        }
        drive.drive(forward, strafe, turn, !aligning);

        intake.run(gamepad1.right_trigger, gamepad1.left_trigger);
        updateFeed();
        updateTurret();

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
        if (vision != null) {
            FtcDashboard.getInstance().stopCameraStream();
            vision.close();
        }
        if (intake != null) {
            intake.stop();
        }
        if (transfer != null) {
            transfer.stop();
        }
        if (shooter != null) {
            shooter.stop();
        }
        if (drive != null) {
            drive.stop();
        }
    }

    private void handleButtons() {
        boolean shooterToggle = gamepad1.start || gamepad1.options;
        if (shooterToggle && !lastShooterToggle) {
            shooter.toggle();
        }
        lastShooterToggle = shooterToggle;

        if (gamepad1.left_bumper && !lastFlowerFlap) {
            flowerFlap.toggle();
        }
        lastFlowerFlap = gamepad1.left_bumper;

        if (gamepad1.share && !lastResetPose) {
            applyCornerResetPose();
            turretHoldForward = false;
            shooter.setTargetVelocity(BASELINE_VELOCITY);
            if (poseFusion != null) {
                poseFusion.resetToOdometry();
            }
        }
        lastResetPose = gamepad1.share;

        if (gamepad1.dpad_up && !lastDpadUp) {
            shooter.setTargetVelocity(Range.clip(
                    shooter.getTargetVelocity() + VELOCITY_STEP, MIN_VELOCITY, MAX_VELOCITY));
        }
        if (gamepad1.dpad_down && !lastDpadDown) {
            shooter.setTargetVelocity(Range.clip(
                    shooter.getTargetVelocity() - VELOCITY_STEP, MIN_VELOCITY, MAX_VELOCITY));
        }
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;

        if (gamepad1.dpad_right && !lastDpadRight) {
            recordSample();
        }
        if (gamepad1.dpad_left && !lastDpadLeft && sampleCount > 0) {
            sampleCount--;
            statusLine = "UNDO sample " + sampleCount;
        }
        lastDpadRight = gamepad1.dpad_right;
        lastDpadLeft = gamepad1.dpad_left;
    }

    private void recordSample() {
        double dist = recordDistance();
        if (!Double.isFinite(dist)) {
            statusLine = "NO DISTANCE";
            return;
        }
        if (sampleCount >= MAX_SAMPLES) {
            statusLine = "BUFFER FULL";
            return;
        }
        sampleDist[sampleCount] = dist;
        sampleVel[sampleCount] = shooter.getTargetVelocity();
        sampleCount++;
        statusLine = String.format(Locale.US, "SAVED %.1f in @ %.0f",
                dist, shooter.getTargetVelocity());
    }

    private double recordDistance() {
        switch (RECORD_SOURCE) {
            case 1:
                return lastOdoDist;
            case 2:
                return lastCamDist;
            default:
                return lastKfDist;
        }
    }

    private String recordSourceName() {
        switch (RECORD_SOURCE) {
            case 1:
                return "ODO";
            case 2:
                return "CAMERA";
            default:
                return "KALMAN";
        }
    }

    private void updateFeed() {
        boolean intakeActive = intake.isActive(gamepad1.right_trigger, gamepad1.left_trigger);
        feeding = gamepad1.right_bumper;
        shooter.setFeeding(feeding && shooter.isRunning());

        if (feeding) {
            transfer.setPower(TRANSFER_SHOOT_POWER);
        } else if (intakeActive) {
            transfer.setPower(-TRANSFER_REVERSE_POWER);
        } else {
            transfer.setPower(0.0);
        }
    }

    private void updateTurret() {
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

        turret.aimAt(follower, GOAL_X, GOAL_Y, hiveChanged);
        hiveChanged = false;
    }

    private void updateActiveHive() {
        Pose pose = follower.pose();
        boolean audienceSide = GoalAlign.isAudienceSide(pose.y());
        hiveChanged = audienceSide != lastAudienceSide;
        lastAudienceSide = audienceSide;
        GoalAlign.applyActiveGoal(pose.y(), redAlliance);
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
        applyStartPose();
        if (vision != null) {
            vision.setRedAlliance(redAlliance);
        }
    }

    private boolean defaultStartNear() {
        double y = redAlliance ? RED_TELEOP_START_Y : BLUE_TELEOP_START_Y;
        return y < FIELD_MID_Y;
    }

    private void applyStartPose() {
        double sx = redAlliance ? RED_TELEOP_START_X : BLUE_TELEOP_START_X;
        double sy = redAlliance ? RED_TELEOP_START_Y : BLUE_TELEOP_START_Y;
        double sh = redAlliance ? RED_TELEOP_START_HEADING_DEG : BLUE_TELEOP_START_HEADING_DEG;
        double goalY = startNear ? AUDIENCE_GOAL_Y : SCORING_GOAL_Y;
        GOAL_X = redAlliance ? RED_GOAL_X : BLUE_GOAL_X;
        GOAL_Y = goalY;
        START_X = sx;
        START_Y = sy;
        START_HEADING_DEG = sh;
        follower.setPose(PoseFactory.degrees().of(sx, sy, sh));
        lastAudienceSide = GoalAlign.isAudienceSide(sy);
        hiveChanged = false;
        GoalAlign.applyActiveGoal(sy, redAlliance);
    }

    private void applyCornerResetPose() {
        double x = redAlliance ? RED_TELEOP_RESET_X : BLUE_TELEOP_RESET_X;
        double y = redAlliance ? RED_TELEOP_RESET_Y : BLUE_TELEOP_RESET_Y;
        double h = redAlliance ? RED_TELEOP_RESET_HEADING_DEG : BLUE_TELEOP_RESET_HEADING_DEG;
        follower.setPose(PoseFactory.degrees().of(x, y, h));
        lastAudienceSide = GoalAlign.isAudienceSide(y);
        hiveChanged = false;
        GoalAlign.applyActiveGoal(y, redAlliance);
        resetTurretForward();
    }

    private void resetTurretForward() {
        turretHoldForward = true;
        turret.holdForward();
    }

    private double hypotToGoal(double x, double y) {
        return Math.hypot(GOAL_X - x, GOAL_Y - y);
    }

    private String title() {
        return "Distance_Regression_Tuner";
    }

    private void showTelemetry() {
        DistanceRegression.Fit linear =
                DistanceRegression.linear(sampleDist, sampleVel, sampleCount);
        DistanceRegression.Fit quad =
                DistanceRegression.quadratic(sampleDist, sampleVel, sampleCount);

        telemetry.addLine(title());
        telemetry.addData("Status", statusLine);
        telemetry.addData("Hive", "%s  goal (%.1f, %.1f)",
                lastAudienceSide ? "AUDIENCE" : "SCORING", GOAL_X, GOAL_Y);
        telemetry.addData("Dist KF / odo / cam", "%.1f / %.1f / %.1f in",
                lastKfDist, lastOdoDist, lastCamDist);
        telemetry.addData("Record source", recordSourceName());
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f",
                follower.pose().x(), follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Turret", "%.3f  aim %.1f deg%s",
                turret.getPosition(), turret.getAimDegrees(),
                turretHoldForward ? "  HOLD" : "");
        telemetry.addData("Shooter", "%s  %.0f / %.0f  %s",
                shooter.isRunning() ? "ON" : "OFF",
                shooter.getVelocity(), shooter.getTargetVelocity(),
                shooter.atSpeed() ? "READY" : "SPINNING");
        telemetry.addData("Baseline / offset", "%.0f / %+.0f",
                BASELINE_VELOCITY, shooter.getTargetVelocity() - BASELINE_VELOCITY);
        telemetry.addData("Samples", sampleCount);
        if (sampleCount > 0) {
            telemetry.addData("Last", "%.1f in @ %.0f",
                    sampleDist[sampleCount - 1], sampleVel[sampleCount - 1]);
        }
        telemetry.addData("Linear", linear.valid
                ? String.format(Locale.US, "%s   R^2 %.3f", linear.equation(), linear.rSquared)
                : linear.status);
        telemetry.addData("Quad", quad.valid
                ? String.format(Locale.US, "%s   R^2 %.3f", quad.equation(), quad.rSquared)
                : quad.status);
        if (linear.valid && Double.isFinite(lastKfDist)) {
            telemetry.addData("Predicted vel", "%.0f", linear.predict(lastKfDist));
        }
        if (poseFusion != null) {
            poseFusion.addTelemetry(telemetry);
        } else if (vision != null) {
            vision.addTelemetry(telemetry);
        }
        telemetry.addLine("D-pad R record | L undo | U/D vel | Share reset");
        telemetry.update();
    }
}
