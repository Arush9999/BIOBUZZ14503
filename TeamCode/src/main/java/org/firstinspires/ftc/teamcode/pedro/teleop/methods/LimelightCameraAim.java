package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import static com.pedropathing.ivy.commands.Commands.infinite;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants;

/** Limelight turret aim from upright-cell goal-center tx. */
@Config
public class LimelightCameraAim {

    public static double SIGN = -1.0;
    public static double KP = 0.35;
    public static double MAX_STEP_POS = 0.012;
    public static double MAX_STEP_LARGE = 0.04;
    public static double LARGE_ERROR_DEG = 12.0;
    public static long SETTLE_MS = 60;
    public static double SETTLE_MS_PER_POS = 1800;
    public static double DEADBAND_TOL_IN = 0.8;
    public static double REACQUIRE_TOL_IN = 1.6;
    public static double DEADBAND_MIN_DEG = 0.3;
    public static double DEADBAND_MAX_DEG = 1.5;
    public static double REACQUIRE_MAX_DEG = 3.0;
    public static double DEADBAND_DEG = 0.7;
    public static double REACQUIRE_DEG = 1.5;
    public static double MIN_STEP_POS = 0.0012;
    public static long LOST_TIMEOUT_MS = 250;
    public static int MIN_TAGS = 1;

    private final LimelightVision vision;
    private final Turret turret;

    private boolean active = true;
    private boolean locked = false;
    private boolean holding = false;
    private double lastErrorDeg = Double.NaN;
    private double lastGoalTx = Double.NaN;
    private double lastRangeIn = Double.NaN;
    private double lastDeadbandDeg = DEADBAND_DEG;
    private int lastCell = -1;
    private int lastTagCount = 0;
    private long lastSeenMs = 0L;
    private long acceptCaptureAfterMs = 0L;
    private String status = "OFF";

    public LimelightCameraAim(LimelightVision vision, Turret turret) {
        this.vision = vision;
        this.turret = turret;
    }

    public void setActive(boolean active) {
        this.active = active;
        if (!active) {
            holding = false;
            status = "OFF";
        }
    }

    public boolean isActive() {
        return active;
    }

    public void reset() {
        locked = false;
        holding = false;
        lastErrorDeg = Double.NaN;
        lastGoalTx = Double.NaN;
        lastRangeIn = Double.NaN;
        lastCell = -1;
        lastTagCount = 0;
        lastSeenMs = 0L;
        acceptCaptureAfterMs = 0L;
        status = active ? "RESET" : "OFF";
    }

    public Command adjustCommand() {
        return infinite(this::adjust);
    }

    public void adjust() {
        if (!active) {
            status = "OFF";
            return;
        }

        long now = System.currentTimeMillis();
        status = "CAMERA";

        int cell = vision.getUprightCell();
        int tagCount = cell >= 0 ? vision.getVisibleTagCount(cell) : 0;

        if (cell < 0 || tagCount < MIN_TAGS) {
            lastErrorDeg = Double.NaN;
            lastGoalTx = Double.NaN;
            lastRangeIn = Double.NaN;
            lastCell = -1;
            lastTagCount = 0;
            holding = false;
            if (now - lastSeenMs > LOST_TIMEOUT_MS) {
                locked = false;
            }
            status = vision.hasValidFrame() ? "NO UPRIGHT CELL" : "NO CAMERA";
            return;
        }

        if (lastCell >= 0 && cell != lastCell) {
            acceptCaptureAfterMs = 0L;
            holding = false;
        }

        lastSeenMs = now;
        lastCell = cell;
        lastTagCount = tagCount;
        locked = true;

        if (!vision.hasNewFrame() || !vision.isFrameCapturedAfter(acceptCaptureAfterMs)) {
            return;
        }

        double goalTx = vision.uprightGoalCenterTx(cell);
        if (!Double.isFinite(goalTx)) {
            status = "NO GOAL TX";
            return;
        }

        lastGoalTx = goalTx;
        lastRangeIn = vision.uprightRangeInches(cell);
        double error = goalTx;
        lastErrorDeg = error;
        double absError = Math.abs(error);

        double deadband = holdBandDeg(DEADBAND_TOL_IN, lastRangeIn,
                DEADBAND_MIN_DEG, DEADBAND_MAX_DEG, DEADBAND_DEG);
        double reacquire = holdBandDeg(REACQUIRE_TOL_IN, lastRangeIn,
                DEADBAND_MIN_DEG + 0.4, REACQUIRE_MAX_DEG, REACQUIRE_DEG);
        if (reacquire < deadband + 0.4) {
            reacquire = deadband + 0.4;
        }
        lastDeadbandDeg = deadband;

        if (holding) {
            if (absError <= reacquire) {
                status = "HOLD";
                return;
            }
            holding = false;
        } else if (absError <= deadband) {
            holding = true;
            status = "HOLD";
            return;
        }

        double deltaPos = SIGN * -error * KP * Constants.TURRET_DEGREE_TO_SERVO;
        double maxStep = Math.abs(error) >= LARGE_ERROR_DEG ? MAX_STEP_LARGE : MAX_STEP_POS;
        deltaPos = Range.clip(deltaPos, -maxStep, maxStep);

        if (Math.abs(deltaPos) < MIN_STEP_POS) {
            holding = true;
            status = "HOLD";
            return;
        }

        turret.setPosition(turret.getPosition() + deltaPos);
        long settleMs = SETTLE_MS + (long) (Math.abs(deltaPos) * SETTLE_MS_PER_POS);
        acceptCaptureAfterMs = now + settleMs;
        status = "SEEK";
    }

    private static double holdBandDeg(double tolIn, double rangeIn,
                                      double minDeg, double maxDeg, double fallbackDeg) {
        if (!Double.isFinite(rangeIn) || rangeIn < 1.0) {
            return fallbackDeg;
        }
        double deg = Math.toDegrees(Math.atan(tolIn / rangeIn));
        return Range.clip(deg, minDeg, maxDeg);
    }

    public boolean isLocked() {
        return locked;
    }

    public boolean isHolding() {
        return holding;
    }

    public double getErrorDeg() {
        return lastErrorDeg;
    }

    public void addTelemetry(Telemetry telemetry) {
        String state;
        if (!active) {
            state = "OFF";
        } else if (holding) {
            state = "HOLD";
        } else if (locked) {
            state = "SEEK";
        } else {
            state = "LOST";
        }
        telemetry.addData("AutoAim", "CAMERA | %s | %s", state, status);
        telemetry.addData("Cell / tags", "%d / %d", lastCell, lastTagCount);
        telemetry.addData("Goal tx / err", "%.2f / %.2f", lastGoalTx, lastErrorDeg);
        telemetry.addData("Range in / hold deg", "%.0f / %.2f", lastRangeIn, lastDeadbandDeg);
        telemetry.addData("Camera", vision.hasValidFrame());
    }
}
