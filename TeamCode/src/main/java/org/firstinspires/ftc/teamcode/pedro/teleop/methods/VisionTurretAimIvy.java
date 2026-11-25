package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.groups.Groups.parallel;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants;

/**
 * Ivy version of VisionTurretAim (average tag error aim).
 *
 * The work is split into three Ivy commands that run in parallel every loop:
 *   readCommand()    -> vision.update()   (pull the newest Limelight frame)
 *   measureCommand() -> measure()         (choose the cell, compute the tag error)
 *   adjustCommand()  -> adjust()          (ease the turret, hard-stop, settle logic)
 *
 * trackCommand() bundles all three in that order:
 *     schedule(aim.trackCommand());
 *
 * Ivy interleaves commands inside the same OpMode loop (one Scheduler.execute() per loop); it is
 * not a second thread. update(follower) is kept so it is a drop-in for VisionTurretAim.
 *
 * Motion behavior (same as VisionTurretAim):
 *  - A settled camera frame produces a servo SETPOINT; the turret eases toward it.
 *  - After arriving it waits SETTLE_MS before trusting a frame (camera latency).
 *  - HARD STOP: inside DEADBAND_DEG the turret is frozen and gets no servo commands until
 *    |error| exceeds RELEASE_DEG.
 *
 * Sign convention (from Turret): position HIGH->LOW = CW, LOW->HIGH = CCW.
 * Limelight tx > 0 means target is RIGHT of the crosshair => rotate CW => position decreases.
 */
@Config
public class VisionTurretAimIvy {

    // ---------------- TUNABLES (FTC Dashboard) ----------------
    /** +1 or -1. Flip if turret turns away from the hive. */
    public static double SIGN = -1.0;

    /** Fraction of a large error corrected per move. */
    public static double KP = 0.8;
    /** Fraction of a small error corrected per move. */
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
    /** Max turret speed in servo-position units per second. */
    public static double MAX_VEL = 0.8;
    /** Easing rate (1/s). */
    public static double EASE_RATE = 10.0;
    /** Slowest allowed speed (pos/s) so the turret always finishes its move. */
    public static double MIN_VEL = 0.12;
    /** Within this of the setpoint counts as arrived (servo-position units). */
    public static double ARRIVE_EPS = 0.0005;

    /** Wait after the turret ARRIVES before trusting a camera frame (ms). */
    public static long SETTLE_MS = 60;
    /** How long after losing the hive before falling back to odometry. */
    public static long LOST_TIMEOUT_MS = 250;
    /** Minimum visible tags in the chosen cell to trust it. */
    public static int MIN_TAGS = 1;

    private final LimelightVision vision;
    private final Turret turret;
    private Follower follower;

    private boolean active = true;

    // Measurement (written by measure(), read by adjust()).
    private boolean mVisible = false;
    private double mAvgTx = Double.NaN;
    private int mCell = -1;
    private boolean mNew = false;

    // Controller state.
    private boolean locked = false;
    private boolean tracking = false;
    private boolean holding = false;
    private boolean moving = false;
    private double setpoint = 0.5;
    private long arrivedMs = 0;

    private double lastErrorDeg = Double.NaN;
    private int lastTagCount = 0;
    private long lastSeenMs = 0;
    private long lastNs = 0;

    private double errSum = 0.0;
    private int errCount = 0;

    public VisionTurretAimIvy(LimelightVision vision, Turret turret) {
        this(vision, turret, null);
    }

    /** Pass a Follower for odometry fallback when the hive is lost, or null for vision-only. */
    public VisionTurretAimIvy(LimelightVision vision, Turret turret, Follower follower) {
        this.vision = vision;
        this.turret = turret;
        this.follower = follower;
    }

    public void setFollower(Follower follower) {
        this.follower = follower;
    }

    /** When inactive, measure() and adjust() do nothing and the turret is left alone. */
    public void setActive(boolean active) {
        this.active = active;
    }

    public boolean isActive() {
        return active;
    }

    // ---------------- Ivy commands ----------------

    /** Reads the newest Limelight frame every loop. */
    public Command readCommand() {
        return infinite(vision::update);
    }

    /** Turns the latest frame into a tag error every loop. */
    public Command measureCommand() {
        return infinite(this::measure);
    }

    /** Moves / holds the turret every loop. */
    public Command adjustCommand() {
        return infinite(this::adjust);
    }

    /** Read THEN measure, one after the other every loop (guaranteed order). */
    public Command senseCommand() {
        return infinite(() -> {
            vision.update();
            measure();
        });
    }

    /** (read -> measure) running in parallel with adjust. */
    public Command trackCommand() {
        return parallel(senseCommand(), adjustCommand());
    }

    // ---------------- plain-call API (drop-in for VisionTurretAim) ----------------

    /** Call vision.update() first. Vision-only aiming. */
    public void update() {
        measure();
        adjust();
    }

    /** Call vision.update() first. Aiming with odometry fallback. */
    public void update(Follower follower) {
        this.follower = follower;
        update();
    }

    // ---------------- MEASURE: read the camera result ----------------

    public void measure() {
        if (!active) {
            tracking = false;
            moving = false;
            holding = false;
            locked = false;
            mVisible = false;
            mNew = false;
            return;
        }

        int cell = bestCell();
        double avgTx = cell >= 0 ? averageTx(cell) : Double.NaN;

        mCell = cell;
        mAvgTx = avgTx;
        mVisible = cell >= 0 && Double.isFinite(avgTx);
        // Accumulate so a new frame is never missed; adjust() clears it once used.
        mNew = mNew || vision.hasNewFrame();
    }

    // ---------------- ADJUST: move the turret ----------------

    public void adjust() {
        if (!active) {
            return;
        }

        long now = System.currentTimeMillis();
        long nowNs = System.nanoTime();
        double dt = lastNs == 0L ? 0.02 : Range.clip((nowNs - lastNs) / 1.0e9, 0.001, 0.1);
        lastNs = nowNs;

        if (mVisible) {
            lastSeenMs = now;
            locked = true;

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
            if (!moving && mNew && now - arrivedMs >= SETTLE_MS) {
                processFrame(mAvgTx - TX_OFFSET_DEG);
            }
            mNew = false;
            return;
        }

        // Hive not visible: finish any move in progress, then hold.
        lastErrorDeg = Double.NaN;
        resetFilter();
        stepTurret(dt, now);
        mNew = false;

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
    private void processFrame(double error) {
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
            setpoint = pos; // already at a travel limit
            holding = true;
        } else {
            moving = true;
        }
    }

    /** Ease the turret toward the setpoint. Sends nothing when idle. */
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

    /** Average tx of the visible tags in a cell. */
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
        telemetry.addLine("----- VISION AIM (IVY) -----");
        telemetry.addData("Hive Locked", locked);
        telemetry.addData("Holding (stopped)", holding);
        telemetry.addData("Moving", moving);
        telemetry.addData("Using Cell", mCell);
        telemetry.addData("Tags In Cell", lastTagCount);
        telemetry.addData("Error (deg)", lastErrorDeg);
        telemetry.addData("Turret Position", turret.getPosition());
        telemetry.addData("Setpoint", setpoint);
    }
}
