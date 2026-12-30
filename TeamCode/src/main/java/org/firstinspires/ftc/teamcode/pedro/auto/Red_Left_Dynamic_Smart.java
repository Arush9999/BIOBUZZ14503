package org.firstinspires.ftc.teamcode.pedro.auto;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.INTAKE_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_TARGET_VELOCITY;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_REVERSE_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_SHOOT_POWER;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.misc.Constants;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.ArducamVision;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.FlowerFlap;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Intake;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.TagGeometry;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.TagVisibilityWindow;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Transfer;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Turret;
import org.firstinspires.ftc.vision.VisionPortal;

import java.util.List;

/**
 * Copy of {@link Red_Left_Dynamic} with a faster, safer hive tip check.
 *
 * <p>A tipped hive hides its tags. Flow after the preload shot and seq1:
 * <ol>
 *   <li>Drive seq1Path3 slowly with the turret auto-aimed at this side's cell, watching the
 *       last 10 fresh camera frames.</li>
 *   <li>No tags in those 10 frames: tipped, go straight to the far side (sequence 2a).</li>
 *   <li>Tags seen (or not enough good frames): stop and recheck 10 fresh frames standing still.
 *       Recheck shows no tags: tipped, far side. Otherwise score the near side again
 *       (back to the preload spot, shoot), then go to the far side.</li>
 * </ol>
 * Only fresh, non-stale frames count, so a camera problem can never look like a tip.
 * Sequence 2b is not used.
 */
@Autonomous(name = "Red_Left_Dynamic_Smart", group = "Auto")
public class Red_Left_Dynamic_Smart extends OpMode {

    private static final double SLOW_SPEED = 0.25;
    private static final long PRELOAD_SPINUP_MS = 3500;
    private static final long PRELOAD_SHOT_MS = 1500;
    private static final long SHOT_MS = 1500;
    private static final long PRE_SHOT_WAIT_MS = 1000;
    private static final long FLAP_WAIT_MS = 100;
    private static final long PATH_WAIT_MS = 1000;
    private static final double TURRET_PRELOAD_POS = 0.375;
    private static final double TURRET_MIDDLE_POS = 0.15;
    private static final double TURRET_LAST_POS = 0.75;
    private static final double SHOOTER_MIDDLE_VELOCITY = 1545;
    private static final double SHOOTER_LAST_VELOCITY = 1560;

    // ---- Tip check settings ----
    private static final boolean RED_ALLIANCE = true;
    /** Cell the preload shot goes into and the camera watches: 1 = red audience cell (34-37). */
    private static final int TARGET_CELL = 1;
    /** Fresh frames looked at, while moving and again when stopped. */
    private static final int WINDOW_FRAMES = 10;
    /** Frames out of the window that must see tags to call them visible (not tipped). */
    private static final int MIN_VISIBLE_FRAMES = 3;
    /** Path speed for seq1Path3 while the camera watches the hive. */
    private static final double OBSERVE_SPEED = 0.35;
    /** After stopping, let the robot and turret settle before rechecking. */
    private static final long RECHECK_SETTLE_MS = 300;
    /** Longest the stopped recheck may take to collect its frames. */
    private static final long RECHECK_TIMEOUT_MS = 1500;
    /** Check pose = end of seq1Path3 (seq1Point3 in Paths_Red_Left_Dynamic). Keep in sync. */
    private static final Pose CHECK_POSE = PoseFactory.degrees().of(24, 12, 180);

    private enum Phase { WAITING, WATCHING_MOVING, SETTLING, RECHECKING, DONE }

    private final Paths_Red_Left_Dynamic paths = new Paths_Red_Left_Dynamic();
    private final TagVisibilityWindow window = new TagVisibilityWindow(WINDOW_FRAMES, MIN_VISIBLE_FRAMES);

    private List<LynxModule> hubs;
    private Follower follower;
    private FlowerFlap flowerFlap;
    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;
    private Turret turret;
    private ArducamVision vision;
    private String visionError = null;
    private double transferPower = 0;
    private boolean shooterOn = false;

    private double targetX;
    private double targetY;
    private Phase phase = Phase.WAITING;
    private TagVisibilityWindow.Result movingResult = TagVisibilityWindow.Result.UNKNOWN;
    private TagVisibilityWindow.Result recheckResult = TagVisibilityWindow.Result.UNKNOWN;
    private boolean recheckRan = false;
    private boolean hiveTipped = false;
    private String decision = "-";

    // DEBUG-TELEMETRY (camera diagnosis, remove or trim later): loop timing only.
    private long lastLoopNs = 0L;
    private double loopMs = 0.0;
    private double maxLoopMs = 0.0;
    // END DEBUG-TELEMETRY

    @Override
    public void init() {
        Scheduler.reset();

        // Manual bulk caching (as in TeleOp) keeps the loop fast so camera frames stay fresh.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        follower = Constants.create(hardwareMap);
        follower.setPose(paths.startPose());
        flowerFlap = new FlowerFlap(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        shooter.setTargetVelocity(SHOOTER_TARGET_VELOCITY);
        turret = new Turret(hardwareMap);
        turret.setPosition(TURRET_PRELOAD_POS);

        // A camera failure must not crash the auto; the check then never sees fresh frames,
        // reads UNKNOWN, and the auto scores the near side before leaving.
        try {
            vision = new ArducamVision(hardwareMap, RED_ALLIANCE);
        } catch (RuntimeException e) {
            vision = null;
            visionError = e.getMessage();
        }

        double[] opening = TagGeometry.openingFieldXy(TARGET_CELL, RED_ALLIANCE);
        targetX = opening[0];
        targetY = opening[1];

        telemetry.addLine("Red_Left_Dynamic_Smart");
        telemetry.addData("Target vel", "%.0f", SHOOTER_TARGET_VELOCITY);
        telemetry.update();
    }

    @Override
    public void init_loop() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        // Run the camera during init so exposure is already set when Start is pressed.
        if (vision != null) {
            vision.update();
        }

        // DEBUG-TELEMETRY: camera status before Start.
        telemetry.addLine("Red_Left_Dynamic_Smart");
        if (vision != null) {
            vision.addTelemetry(telemetry);
        } else {
            telemetry.addData("Arducam", "FAILED: %s", visionError);
        }
        telemetry.update();
        // END DEBUG-TELEMETRY
    }

    @Override
    public void start() {
        if (vision != null) {
            vision.start();
        }
        intake.setPower(INTAKE_POWER);
        schedule(sequential(
                preloadShot(),
                follow(follower, paths.seq1Path1()),
                follow(follower, paths.seq1Path2().with(Constants.foresightConfig.maxPathSpeed.at(SLOW_SPEED))),

                // 1. Watch the hive while driving slowly to the check pose.
                instant(() -> {
                    window.reset();
                    phase = Phase.WATCHING_MOVING;
                }),
                follow(follower, paths.seq1Path3().with(Constants.foresightConfig.maxPathSpeed.at(OBSERVE_SPEED))),
                instant(() -> movingResult = window.result()),

                // 2. No tags while moving = tipped. Anything else: stop and recheck.
                conditional(
                        () -> movingResult == TagVisibilityWindow.Result.NOT_VISIBLE,
                        instant(() -> finishCheck(true, "TIPPED (moving check)")),
                        stoppedRecheck()
                ),

                // 3. Not confirmed tipped: score the near side again before leaving.
                conditional(
                        () -> hiveTipped,
                        instant(() -> { }),
                        scoreNearSide()
                ),

                // 4. Far side.
                sequence2a()
        ));
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }

        // DEBUG-TELEMETRY: loop time, since a slow loop makes camera frames go stale (>100 ms).
        long nowNs = System.nanoTime();
        if (lastLoopNs != 0L) {
            loopMs = (nowNs - lastLoopNs) / 1.0e6;
            maxLoopMs = Math.max(maxLoopMs, loopMs);
        }
        lastLoopNs = nowNs;
        // END DEBUG-TELEMETRY

        if (vision != null) {
            vision.update();
        }
        follower.update();
        if (isWatching()) {
            turret.aimAt(follower, targetX, targetY, true);
        }
        if (phase == Phase.WATCHING_MOVING || phase == Phase.RECHECKING) {
            window.addFrame(isFreshFrame(), targetTagCount());
        }
        Scheduler.execute();
        intake.setPower(INTAKE_POWER);
        transfer.setPower(transferPower);
        if (shooterOn) {
            shooter.setRunning(true);
            shooter.update();
        }

        telemetry.addData("Pose", follower.pose());
        telemetry.addData("Following", follower.following());
        telemetry.addData("Hive tipped", hiveTipped);
        telemetry.addData("Decision", decision);
        telemetry.addData("Shooter", "%.0f / %.0f", shooter.getShooter().getVelocity(), shooter.getTargetVelocity());

        // DEBUG-TELEMETRY: tip check and camera diagnostics. Remove this block when done.
        telemetry.addData("Loop ms (now / max)", "%.1f / %.1f", loopMs, maxLoopMs);
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Turret pos", "%.3f", turret.getPosition());
        telemetry.addData("Check phase", phase);
        telemetry.addData("Window visible / frames / size", "%d / %d / %d",
                window.getVisibleFrames(), window.getFrames(), window.getSize());
        telemetry.addData("Window stale frames", window.getStaleFrames());
        telemetry.addData("Moving check / recheck", "%s / %s",
                movingResult, recheckRan ? recheckResult : "skipped");
        if (vision != null) {
            telemetry.addData("Target cell tags (cell0 / cell1)", "%d (%d / %d)",
                    targetTagCount(), vision.getVisibleTagCount(0), vision.getVisibleTagCount(1));
            vision.addTelemetry(telemetry); // camera state, FPS, frame age, valid/new, exposure
        } else {
            telemetry.addData("Arducam", "FAILED: %s", visionError);
        }
        // END DEBUG-TELEMETRY

        telemetry.update();
    }

    @Override
    public void stop() {
        intake.stop();
        transfer.stop();
        shooter.stop();
        if (vision != null) {
            vision.close();
        }
    }

    /** Stop at the check pose, settle, then look at 10 fresh frames standing still. */
    private Command stoppedRecheck() {
        return sequential(
                instant(() -> {
                    recheckRan = true;
                    phase = Phase.SETTLING;
                }),
                waitMs(RECHECK_SETTLE_MS),
                instant(() -> {
                    window.reset();
                    phase = Phase.RECHECKING;
                }),
                race(
                        waitUntil(window::isFull),
                        waitMs(RECHECK_TIMEOUT_MS)
                ),
                instant(() -> {
                    recheckResult = window.result();
                    boolean tipped = recheckResult == TagVisibilityWindow.Result.NOT_VISIBLE;
                    finishCheck(tipped, tipped ? "TIPPED (stopped recheck)"
                            : recheckResult == TagVisibilityWindow.Result.VISIBLE
                            ? "NOT TIPPED: score near side"
                            : "UNKNOWN: score near side");
                })
        );
    }

    private void finishCheck(boolean tipped, String why) {
        hiveTipped = tipped;
        decision = why;
        phase = Phase.DONE;
    }

    /** Back to the preload spot, shoot into this side's cell, return to the check pose. */
    private Command scoreNearSide() {
        return sequential(
                follow(follower, paths.seq2bPath1()),
                shotAfterPath(TURRET_PRELOAD_POS, SHOOTER_TARGET_VELOCITY),
                follow(follower, line(paths.startPose(), CHECK_POSE).constant(CHECK_POSE))
        );
    }

    private boolean isWatching() {
        return phase == Phase.WATCHING_MOVING || phase == Phase.SETTLING || phase == Phase.RECHECKING;
    }

    private boolean isFreshFrame() {
        return vision != null
                && vision.getVisionPortal().getCameraState() == VisionPortal.CameraState.STREAMING
                && vision.hasValidFrame()
                && vision.hasNewFrame();
    }

    /** Red vision is constructed with redAlliance=true, so these counts ignore blue tags. */
    private int targetTagCount() {
        return vision != null ? vision.getVisibleTagCount(TARGET_CELL) : 0;
    }

    private Command sequence2a() {
        return sequential(
                follow(follower, paths.seq2aPath1()),
                shotAfterPath(TURRET_MIDDLE_POS, SHOOTER_MIDDLE_VELOCITY),

                follow(follower, paths.seq2aPath2()),
                flowerFlap.downCommand(),
                waitMs(FLAP_WAIT_MS),
                follow(follower, paths.seq2aPath3()),
                waitMs(PATH_WAIT_MS),
                shotAfterPath(TURRET_MIDDLE_POS, SHOOTER_MIDDLE_VELOCITY),

                follow(follower, paths.seq2aPath4()),
                follow(follower, paths.seq2aPath5()),
                follow(follower, paths.seq2aPath6()),
                waitMs(PATH_WAIT_MS),
                follow(follower, paths.seq2aPath7()),
                follow(follower, paths.seq2aPath8()),
                shotAfterPath(TURRET_LAST_POS, SHOOTER_LAST_VELOCITY),

                flowerFlap.upCommand(),
                waitMs(FLAP_WAIT_MS),
                follow(follower, paths.seq2aPath9())
        );
    }

    private Command preloadShot() {
        return sequential(
                instant(() -> {
                    transferPower = -TRANSFER_REVERSE_POWER;
                    turret.setPosition(TURRET_PRELOAD_POS);
                    shooterOn = true;
                    shooter.setTargetVelocity(SHOOTER_TARGET_VELOCITY);
                    shooter.setRunning(true);
                    shooter.update();
                }),
                waitMs(PRELOAD_SPINUP_MS),
                instant(this::transferForward),
                waitMs(PRELOAD_SHOT_MS),
                instant(this::transferReverse)
        );
    }

    private Command shotAfterPath(double turretPos, double shooterVelocity) {
        return sequential(
                instant(() -> {
                    shooter.setRunning(true);
                    shooter.setTargetVelocity(shooterVelocity);
                    turret.setPosition(turretPos);
                }),
                waitMs(PRE_SHOT_WAIT_MS),
                instant(this::transferForward),
                waitMs(SHOT_MS),
                instant(this::transferReverse)
        );
    }

    private void transferForward() {
        transferPower = TRANSFER_SHOOT_POWER;
    }

    private void transferReverse() {
        transferPower = -TRANSFER_REVERSE_POWER;
    }
}
