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
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Intake;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.LimelightVision;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Transfer;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Turret;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.VisionOdometryFusion;

/**
 * Shared competition teleop. Alliance is fixed by subclasses
 * ({@link BIOBUZZ_TeleOp_Red} / {@link BIOBUZZ_TeleOp_Blue}).
 *
 * Manual turret: starts at 0.5; X/B nudge; A and Y both reset to 0.5.
 */
public abstract class BIOBUZZ_TeleOp extends OpMode {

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
    private boolean lastTargetUp = false;
    private boolean lastTargetDown = false;
    private boolean lastHystLeft = false;
    private boolean lastHystRight = false;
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
        telemetry.setMsTransmissionInterval(100);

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

        telemetry.addLine("BIOBUZZ TELEOP " + (redAlliance ? "RED" : "BLUE") + " (PS5)");
        telemetry.addLine("Init: Dpad Up = near (y=8@90) | Down = far (y=136@270)");
        telemetry.addLine("Shooter ON at play | Turret MANUAL (0.5 default)");
        telemetry.addLine("Pose Kalman: Limelight MegaTag2 + Pinpoint (Y toggles)");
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

        // Y = toggle pose Kalman fusion (turret center still on A)
        boolean fusionToggle = gamepad1.y;
        if (fusionToggle && !lastFusionToggle) {
            poseFusion.setEnabled(!poseFusion.isEnabled());
            if (poseFusion.isEnabled()) {
                poseFusion.resetToOdometry();
            }
        }
        lastFusionToggle = fusionToggle;

        // Dpad U/D = target speed, L/R = hysteresis (match play only; init uses U/D for near/far)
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

    /** X/B nudge turret; A snaps back to center (0.5). Y toggles pose fusion. */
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

        telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
        telemetry.addData("Start", "%s  %.0f, %.0f @ %.0f°",
                startNear ? "NEAR" : "FAR", START_X, START_Y, START_HEADING_DEG);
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
        poseFusion.addTelemetry(telemetry);
        vision.addTelemetry(telemetry);
        telemetry.update();
    }

    private void addControls() {
        telemetry.addLine("----- CONTROLS -----");
        telemetry.addLine("Sticks = drive | RT/LT = intake | RB = transfer | LB = flap");
        telemetry.addLine("Start = shooter | A = turret 0.5 | X/B = turret nudge");
        telemetry.addLine("Y = pose Kalman on/off | Share = reset start pose");
        telemetry.addLine("Dpad U/D = target speed | Dpad L/R = hysteresis");
    }
}
