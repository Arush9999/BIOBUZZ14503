package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants;

/**
 * Closes the loop between LimelightVision and Turret.
 *
 * How it stays smooth and still:
 *  1. When a settled camera frame shows an error, it computes a servo SETPOINT.
 *  2. Every loop the turret eases toward that setpoint with a velocity limit (smooth motion).
 *  3. After the turret ARRIVES it waits SETTLE_MS so the camera frame reflects the final
 *     position, and only then looks at the error again (no reacting to old frames).
 *  4. HARD STOP: once |error| <= DEADBAND_DEG the turret is frozen. No servo commands are
 *     sent at all until |error| > RELEASE_DEG for the confirmation frames.
 *
 * Sign convention (from Turret): position HIGH->LOW = CW, LOW->HIGH = CCW.
 * Limelight tx > 0 means target is RIGHT of the crosshair => rotate CW => position decreases.
 * Flip SIGN if the turret runs away from the target.
 *
 * If the hive is not seen for LOST_TIMEOUT_MS it falls back to odometry aim (when a
 * Follower is provided), otherwise it holds position.
 *
 * Call vision.update() BEFORE calling update() here each loop.
 */
@Config
public class VisionTurretAim2 {

    // ---------------- TUNABLES (FTC Dashboard) ----------------
    /** +1 or -1. Flip if turret turns away from the hive. */
    public static double SIGN = -1.0;

    /** Fraction of a large error corrected per move. */
    public static double KP = 0.8;
    /** Fraction of a small error corrected per move (gentler, avoids overshoot). */
    public static double KP_NEAR = 0.5;
    /** Use KP_NEAR when |error| is within this (deg). */
    public static double NEAR_DEG = 6.0;
    /** Aim offset in degrees (shifts where the shot "centers" in the camera view). */
    public static double TX_OFFSET_DEG = 0.0;

    /** STOP completely when |error| is at or below this (deg). */
    public static double DEADBAND_DEG = 1.5;
    /** After stopping, resume only if |error| exceeds this (deg). Keep > DEADBAND_DEG. */
    public static double RELEASE_DEG = 2.5;
    /** Small errors must persist this many frames (averaged) before the turret moves. */
    public static int CONFIRM_FRAMES = 2;

    /** Max servo-position change requested per correction. */
    public static double MAX_STEP_POS = 0.04;
    /** Max turret speed in servo-position units per second. Lower = smoother/slower. */
    public static double MAX_VEL = 0.8;
    /** Easing rate (1/s). Higher = snappier approach, lower = softer. */
    public static double EASE_RATE = 10.0;
    /** Slowest allowed speed (pos/s) so the turret always finishes its move. */
    public static double MIN_VEL = 0.12;
    /** Within this of the setpoint counts as arrived (servo-position units). */
    public static double ARRIVE_EPS = 0.0005;

    /** Wait after the turret ARRIVES before trusting a camera frame (camera latency, ms). */
    public static long SETTLE_MS = 60;
    /** How long after losing the hive before falling back to odometry. */
    public static long LOST_TIMEOUT_MS = 250;
    /** Minimum visible tags in the chosen cell to trust it. */
    public static int MIN_TAGS = 1;

    private final LimelightVision vision;
    private final Turret turret;

    private boolean locked = false;
    private boolean tracking = false;
    private boolean holding = false;
    private boolean moving = false;
    private double setpoint = 0.5;
    private long arrivedMs = 0;

    private double lastErrorDeg = Double.NaN;
    private int lastCell = -1;
    private int lastTagCount = 0;
    private long lastSeenMs = 0;
    private long lastNs = 0;

    private double errSum = 0.0;
    private int errCount = 0;

    public VisionTurretAim2(LimelightVision vision, Turret turret) {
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
        long nowNs = System.nanoTime();
        double dt = lastNs == 0L ? 0.02 : Range.clip((nowNs - lastNs) / 1.0e9, 0.001, 0.1);
        lastNs = nowNs;

        int cell = bestCell();
        double avgTx = cell >= 0 ? averageTx(cell) : Double.NaN;

        if (cell >= 0 && Double.isFinite(avgTx)) {
            lastSeenMs = now;
            lastCell = cell;
            locked = true;

            // (Re)start tracking from wherever the turret currently is.
            if (!tracking) {
                tracking = true;
                setpoint = turret.getPosition();
                moving = false;
                holding = false;
                arrivedMs = now;
                resetFilter();
            }

            stepTurret(dt, now);

            // Judge the error only when stationary, settled, and the frame is new.
            if (!moving && vision.hasNewFrame() && now - arrivedMs >= SETTLE_MS) {
                processFrame(avgTx - TX_OFFSET_DEG, now);
            }
            return;
        }

        // Hive not visible: finish any move in progress, then hold.
        lastErrorDeg = Double.NaN;
        lastCell = -1;
        lastTagCount = 0;
        resetFilter();
        stepTurret(dt, now);

        if (now - lastSeenMs > LOST_TIMEOUT_MS) {
            locked = false;
            tracking = false;
            moving = false;
            holding = false;
            if (follower != null) {
                turret.aimAtGoal(follower);
            }
        }
    }

    /** Decide whether to start a new move based on the latest settled frame. */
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

        // Inside the deadband: freeze. No servo commands are sent from here on.
        if (absErr <= DEADBAND_DEG) {
            holding = true;
            resetFilter();
            return;
        }

        // Large errors act immediately; small errors are confirmed over several frames.
        errSum += error;
        errCount++;
        int needed = absErr > NEAR_DEG ? 1 : Math.max(1, CONFIRM_FRAMES);
        if (errCount < needed) {
            return;
        }

        double useError = errSum / errCount;
        resetFilter();

        if (Math.abs(useError) <= DEADBAND_DEG) {
            holding = true;
            return;
        }

        double gain = Math.abs(useError) > NEAR_DEG ? KP : KP_NEAR;
        double deltaPos = SIGN * -useError * gain * Constants.TURRET_DEGREE_TO_SERVO;
        deltaPos = Range.clip(deltaPos, -MAX_STEP_POS, MAX_STEP_POS);

        double pos = turret.getPosition();
        setpoint = Range.clip(pos + deltaPos, Constants.TURRET_MIN, Constants.TURRET_MAX);

        if (Math.abs(setpoint - pos) <= ARRIVE_EPS) {
            // Already at a travel limit; nothing more to do.
            setpoint = pos;
            holding = true;
        } else {
            moving = true;
        }
    }

    /** Ease the turret toward the setpoint with a velocity limit. Sends nothing when idle. */
    private void stepTurret(double dt, long now) {
        if (!moving) {
            return;
        }

        double pos = turret.getPosition();
        double delta = setpoint - pos;

        if (Math.abs(delta) <= ARRIVE_EPS) {
            if (delta != 0.0) {
                turret.setPosition(setpoint);
            }
            moving = false;
            arrivedMs = now;
            return;
        }

        double step = delta * EASE_RATE * dt;
        double maxStep = MAX_VEL * dt;
        double minStep = MIN_VEL * dt;
        step = Range.clip(step, -maxStep, maxStep);
        if (Math.abs(step) < minStep) {
            step = Math.signum(delta) * Math.min(Math.abs(delta), minStep);
        }
        turret.setPosition(pos + step);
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

    /** True when the turret has stopped inside the deadband. */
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
        telemetry.addData("Moving", moving);
        telemetry.addData("Using Cell", lastCell);
        telemetry.addData("Tags In Cell", lastTagCount);
        telemetry.addData("Error (deg)", lastErrorDeg);
        telemetry.addData("Turret Position", turret.getPosition());
        telemetry.addData("Setpoint", setpoint);
    }
}
