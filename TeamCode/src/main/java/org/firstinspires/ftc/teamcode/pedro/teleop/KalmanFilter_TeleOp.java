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
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Intake;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.LimelightVision;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.TagGeometry;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Transfer;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Turret;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.VisionOdometryFusion;

/**
 * Competition-style teleop with Pedro + Limelight Kalman pose fusion.
 * Alliance fixed by {@link KalmanFilter_TeleOp_Red} / {@link KalmanFilter_TeleOp_Blue}.
 *
 * Y toggles fusion. Tune KF_* / TagGeometry / LL_* on FTC Dashboard.
 */
public abstract class KalmanFilter_TeleOp extends OpMode {

    protected abstract boolean isRedAlliance();

    private Follower follower;
    private Drivetrain drive;
    private Intake intake;
    private Transfer transfer;
    private FlowerFlap flowerFlap;
    private Shooter shooter;
    private Turret turret;
    private LimelightVision vision;
    private VisionOdometryFusion poseFusion;

    private boolean lastShooterToggle = false;
    private boolean lastFlowerFlap = false;
    private boolean lastResetPose = false;
    private boolean lastTurretCenterA = false;
    private boolean lastFusionToggle = false;
    private boolean redAlliance;
    private boolean startNear = true;
    private boolean feeding = false;
    private double transferPower = 0.0;
    private boolean usingHandoff = false;

    @Override
    public void init() {
        redAlliance = isRedAlliance();

        Scheduler.reset();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(50);

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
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
        poseFusion = new VisionOdometryFusion(vision, follower);

        telemetry.addLine("KALMAN FILTER TELEOP " + (redAlliance ? "RED" : "BLUE"));
        telemetry.addLine("Init: Dpad Up = near | Down = far");
        telemetry.addLine("Y = fusion on/off | Share = reset pose | A = turret 0.5");
        telemetry.addLine("Tune KF_* / TagGeometry / LL_* on Dashboard");
        telemetry.update();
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
        telemetry.addData("Start side", startNear ? "NEAR" : "FAR");
        telemetry.addData("Start pose", "%.0f, %.0f @ %.0f°", START_X, START_Y, START_HEADING_DEG);
        telemetry.addData("Pose source", usingHandoff ? "AUTO HANDOFF" : "START CONSTANTS");
        telemetry.update();
    }

    @Override
    public void start() {
        shooter.setRunning(true);
        turret.setPosition(TURRET_CENTER);
        vision.start();
        poseFusion.resetToOdometry();
        schedule(parallel(
                drive.teleOpCommand(
                        () -> -gamepad1.left_stick_y,
                        () -> gamepad1.left_stick_x,
                        () -> gamepad1.right_stick_x
                ),
                intake.teleOpCommand(
                        () -> gamepad1.right_trigger,
                        () -> gamepad1.left_trigger
                ),
                infinite(this::updateFeed),
                infinite(this::updateManualTurret),
                infinite(this::handleButtons),
                infinite(this::showTelemetry)
        ));
    }

    @Override
    public void loop() {
        follower.update();
        poseFusion.update();
        shooter.update();
        Scheduler.execute();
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

        boolean resetPose = gamepad1.back || gamepad1.share;
        if (resetPose && !lastResetPose) {
            resetStartPose();
            poseFusion.resetToOdometry();
        }
        lastResetPose = resetPose;

        boolean fusionToggle = gamepad1.y;
        if (fusionToggle && !lastFusionToggle) {
            poseFusion.setEnabled(!poseFusion.isEnabled());
            if (poseFusion.isEnabled()) {
                poseFusion.resetToOdometry();
            }
        }
        lastFusionToggle = fusionToggle;
    }

    private void updateManualTurret() {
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
    }

    private void showTelemetry() {
        Pose pose = follower.pose();
        double headingDeg = Math.toDegrees(pose.heading());
        LimelightVision.PedroPose hive = vision.estimatePedroPoseFromHiveTags(headingDeg);
        LimelightVision.PedroPose mt = vision.getBotposePedroInches();

        telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
        telemetry.addData("Fused Pedro", "%.1f, %.1f @ %.0f",
                pose.x(), pose.y(), headingDeg);
        if (hive != null) {
            telemetry.addData("Hive+offsets", "%.1f, %.1f  n=%d",
                    hive.x, hive.y, hive.tagCount);
        } else {
            telemetry.addLine("Hive+offsets: —");
        }
        if (mt != null) {
            telemetry.addData("MegaTag", "%.1f, %.1f  n=%d", mt.x, mt.y, mt.tagCount);
        } else {
            telemetry.addLine("MegaTag: —");
        }
        telemetry.addData("Tag offsets", "outer %.2f  inner %.2f",
                TagGeometry.TAG_OUTER_IN, TagGeometry.TAG_INNER_IN);
        telemetry.addData("Turret", "%.3f", turret.getPosition());
        poseFusion.addTelemetry(telemetry);
        vision.addTelemetry(telemetry);
        telemetry.addLine("Y=fusion | Share=reset | sticks=drive");
        telemetry.update();
    }
}
