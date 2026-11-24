package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants;

/**
 * Closes the loop between LimelightVision and Turret.
 *
 * Every NEW Limelight frame, the horizontal error (tx) of the alliance hive AprilTags
 * is converted to a servo-position correction and applied to the turret.
 *
 * Stability features:
 *  - HARD STOP: once |error| <= DEADBAND_DEG the turret stops and will not move again
 *    until |error| exceeds RELEASE_DEG for CONFIRM_FRAMES frames in a row.
 *  - Small errors are averaged over CONFIRM_FRAMES frames so one noisy frame can't kick it.
 *  - Frames are ignored for a settle time after each move (camera latency).
 *  - Gentler gain near the target.
 *
 * If the hive is not seen for LOST_TIMEOUT_MS, it falls back to odometry aim
 * (when a Follower is provided), otherwise it holds the last position.
 *
 * Call vision.update() BEFORE calling update() here each loop.
 */
@Config
public class VisionTurretAim {

    // ---------------- TUNABLES (FTC Dashboard) ----------------
    /** +1 or -1. Flip if turret turns away from the hive. */
    public static double SIGN = -1.0;
    /** Gain for large errors (fraction of error corrected per move). */
    public static double KP = 0.7;
    /** Gentler gain once |error| is within NEAR_DEG. */
    public static double KP_NEAR = 0.25;
    /** Switch to the gentle gain below this error (deg). */
    public static double NEAR_DEG = 6.0;
    /** Aim offset in degrees (shift where the shot "centers" in the camera view). */
    public static double TX_OFFSET_DEG = 0.0;
    /** STOP correcting when |error| is at or below this (deg). */
    public static double DEADBAND_DEG = 1.5;
    /** After stopping, only resume if |error| rises above this (deg). Keep > DEADBAND_DEG. */
    public static double RELEASE_DEG = 2.5;
    /** Small errors must persist this many new frames (averaged) before moving. */
    public static int CONFIRM_FRAMES = 2;
    /** Max servo-position change per correction. */
    public static double MAX_STEP_POS = 0.03;
    /** Minimum wait after each move before trusting the next frame (camera latency). */
    public static long SETTLE_MS = 60;
    /** Extra wait per unit of servo travel (ms per 1.0 position). */
    public static double SETTLE_MS_PER_POS = 1200;
    /** How long after losing the hive before falling back to odometry. */
    public static long LOST_TIMEOUT_MS = 250;
    /** Minimum visible tags in the chosen cell to trust it. */
    public static int MIN_TAGS = 1;

    private final LimelightVision vision;
    private final Turret turret;

    private boolean locked = false;
    private boolean holding = false;
    private double lastErrorDeg = Double.NaN;
    private int lastCell = -1;
    private int lastTagCount = 0;
    private long lastSeenMs = 0;
    private long lastMoveMs = 0;
    private long settleNeededMs = 0;

    private double errSum = 0.0;
    private int errCount = 0;

    public VisionTurretAim(LimelightVision vision, Turret turret) {
        this.vision = vision;
        this.turret = turret;
    }

    /** Vision-only aiming: holds position when the hive is not visible. */
    public void update() {
        update(null);
    }

    /** Vision aiming with odometry fallback when the hive is lost. */
    public void update(Follower follower) {
        long now = System.currentTimeMillis();

        int cell = bestCell();
        double avgTx = cell >= 0 ? averageTx(cell) : Double.NaN;

        if (cell >= 0 && Double.isFinite(avgTx)) {
            lastSeenMs = now;
            lastCell = cell;
            locked = true;

            // Only act on fresh frames that arrived after the turret settled.
            if (vision.hasNewFrame() && now - lastMoveMs >= settleNeededMs) {
                processFrame(avgTx - TX_OFFSET_DEG, now);
            }
            return;
        }

        // Hive not visible.
        lastErrorDeg = Double.NaN;
        lastCell = -1;
        lastTagCount = 0;
        resetFilter();

        if (now - lastSeenMs > LOST_TIMEOUT_MS) {
            locked = false;
            if (follower != null) {
                turret.aimAtGoal(follower);
            }
        }
    }

    private void processFrame(double error, long now) {
        lastErrorDeg = error;
        double absErr = Math.abs(error);

        // HARD STOP: while holding, ignore everything inside the release band.
        if (holding) {
            if (absErr < RELEASE_DEG) {
                resetFilter();
                return;
            }
            holding = false;
        }

        // Inside the deadband: stop and hold.
        if (absErr <= DEADBAND_DEG) {
            holding = true;
            resetFilter();
            return;
        }

        // Outside the deadband: large errors act immediately,
        // small errors must be confirmed over several frames and are averaged.
        errSum += error;
        errCount++;
        int needed = absErr > NEAR_DEG ? 1 : Math.max(1, CONFIRM_FRAMES);
        if (errCount < needed) {
            return;
        }

        double useError = errSum / errCount;
        resetFilter();

        // If the averaged error fell inside the deadband, stop instead of moving.
        if (Math.abs(useError) <= DEADBAND_DEG) {
            holding = true;
            return;
        }

        double gain = Math.abs(useError) > NEAR_DEG ? KP : KP_NEAR;
        double deltaPos = SIGN * -useError * gain * Constants.TURRET_DEGREE_TO_SERVO;
        deltaPos = Range.clip(deltaPos, -MAX_STEP_POS, MAX_STEP_POS);

        turret.setPosition(turret.getPosition() + deltaPos);
        lastMoveMs = now;
        settleNeededMs = SETTLE_MS + (long) (Math.abs(deltaPos) * SETTLE_MS_PER_POS);
    }

    private void resetFilter() {
        errSum = 0.0;
        errCount = 0;
    }

    // ---------------- helpers ----------------

    /** Cell 0 = first tag group, cell 1 = second, for the active alliance. -1 if none. */
    private int bestCell() {
        int c0 = vision.getVisibleTagCount(0);
        int c1 = vision.getVisibleTagCount(1);
        int best = c1 > c0 ? 1 : 0;
        int count = best == 1 ? c1 : c0;
        lastTagCount = count;
        return (vision.hasValidFrame() && count >= MIN_TAGS) ? best : -1;
    }

    /** Average tx of the visible tags in a cell (readTx filters out the other alliance). */
    private double averageTx(int cell) {
        int base = (vision.isRedAlliance() ? 30 : 38) + cell * 4;
        double sum = 0;
        int n = 0;
        for (int id = base; id < base + 4; id++) {
            double tx = vision.readTx(id);
            if (Double.isFinite(tx)) {
                sum += tx;
                n++;
            }
        }
        return n == 0 ? Double.NaN : sum / n;
    }

    // ---------------- status ----------------

    public boolean isLocked() {
        return locked;
    }

    public boolean isCentered() {
        return locked && holding;
    }

    public double getErrorDeg() {
        return lastErrorDeg;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addLine("----- VISION AIM -----");
        telemetry.addData("Hive Locked", locked);
        telemetry.addData("Holding (stopped)", holding);
        telemetry.addData("Using Cell", lastCell);
        telemetry.addData("Tags In Cell", lastTagCount);
        telemetry.addData("Error (deg)", lastErrorDeg);
        telemetry.addData("Turret Position", turret.getPosition());
    }
}