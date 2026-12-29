package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Turret auto-aim from the turret-mounted Arducam.
 * Uses camera bearing only (no odometry). Call {@link #adjust()} every loop after
 * {@link ArducamVision#update()}.
 * <p>
 * Inspired by the VisionPortal closed loop: react once per new picture, lock onto
 * one upright hive cell, and leave the turret still if the hive is out of view.
 * If the turret turns away from the hive, flip {@link #SIGN}.
 */
@Config
public class ArducamCameraAim {

    /** +1: hive to the left increases turret facing. Flip if the turret hunts the wrong way. */
    public static double SIGN = 1.0;
    /** Fraction of the remaining camera error applied on each new picture. */
    public static double KP = 0.75;
    public static double DEADBAND_DEG = 1.0;
    public static double MAX_STEP_DEG = 20.0;
    /** Extra wait after a move so the next picture is from the new turret angle. */
    public static long SETTLE_MS = 25;
    public static double SETTLE_MS_PER_DEG = 2.0;
    /** Keep the last locked cell this long after it leaves the frame. */
    public static long CELL_LOCK_MS = 500;
    public static long LOST_TIMEOUT_MS = 250;

    private final ArducamVision vision;
    private final Turret turret;

    private boolean active = true;
    private boolean locked = false;
    private boolean holding = false;
    private int lockedCell = -1;
    private long lockedCellLastSeenMs = 0L;
    private long lastSeenMs = 0L;
    private long acceptCaptureAfterMs = 0L;
    private double lastBearingDeg = Double.NaN;
    private double lastTx = Double.NaN;
    private double lastRangeIn = Double.NaN;
    private int lastTagCount = 0;
    private String status = "OFF";

    public ArducamCameraAim(ArducamVision vision, Turret turret) {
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

    public void reset() {
        locked = false;
        holding = false;
        lockedCell = -1;
        lockedCellLastSeenMs = 0L;
        lastSeenMs = 0L;
        acceptCaptureAfterMs = 0L;
        lastBearingDeg = Double.NaN;
        lastTx = Double.NaN;
        lastRangeIn = Double.NaN;
        lastTagCount = 0;
        status = active ? "RESET" : "OFF";
    }

    public void resetCellLock() {
        lockedCell = -1;
        lockedCellLastSeenMs = 0L;
    }

    /**
     * Turns the turret toward the alliance hive using only the camera.
     * Returns true if the hive is in view. If not, the turret stays where it is.
     */
    public boolean adjust() {
        if (!active) {
            status = "OFF";
            return false;
        }

        long now = System.currentTimeMillis();
        status = "CAMERA";

        int cell = selectCell(now);
        if (cell < 0) {
            lastBearingDeg = Double.NaN;
            lastTx = Double.NaN;
            lastRangeIn = Double.NaN;
            lastTagCount = 0;
            holding = false;
            if (now - lastSeenMs > LOST_TIMEOUT_MS) {
                locked = false;
            }
            status = vision.hasValidFrame() ? "NO UPRIGHT CELL" : "NO CAMERA";
            return false;
        }

        lastSeenMs = now;
        lastTagCount = vision.getVisibleTagCount(cell);
        locked = true;

        if (!vision.hasNewFrame() || !vision.isFrameCapturedAfter(acceptCaptureAfterMs)) {
            return true;
        }

        double tx = vision.uprightGoalCenterTx(cell);
        if (!Double.isFinite(tx)) {
            status = "NO GOAL TX";
            return true;
        }

        // ArducamVision tx is +right. Bearing +left matches turret facing.
        double bearing = -tx;
        lastTx = tx;
        lastBearingDeg = bearing;
        lastRangeIn = vision.uprightRangeInches(cell);

        if (Math.abs(bearing) < DEADBAND_DEG) {
            holding = true;
            status = "HOLD";
            return true;
        }

        holding = false;
        double step = Range.clip(SIGN * bearing * KP, -MAX_STEP_DEG, MAX_STEP_DEG);
        turret.setFacingDegrees(turret.getFacingDegrees() + step);
        long settleMs = SETTLE_MS + (long) (Math.abs(step) * SETTLE_MS_PER_DEG);
        acceptCaptureAfterMs = now + settleMs;
        status = "SEEK";
        return true;
    }

    private int selectCell(long nowMs) {
        if (lockedCell >= 0 && vision.isUprightCell(lockedCell)) {
            lockedCellLastSeenMs = nowMs;
            return lockedCell;
        }

        if (lockedCell >= 0 && nowMs - lockedCellLastSeenMs <= CELL_LOCK_MS) {
            return -1;
        }

        int cell = vision.getUprightCell();
        if (cell < 0) {
            return -1;
        }
        lockedCell = cell;
        lockedCellLastSeenMs = nowMs;
        acceptCaptureAfterMs = 0L;
        holding = false;
        return cell;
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
        telemetry.addData("Cell / tags", "%d / %d", lockedCell, lastTagCount);
        telemetry.addData("Hive off by (deg, +left)", "%.2f", lastBearingDeg);
        telemetry.addData("Goal tx / range", "%.2f / %.0f", lastTx, lastRangeIn);
        telemetry.addData("Turret facing", "%.1f", turret.getFacingDegrees());
        telemetry.addData("Camera", vision.hasValidFrame());
    }
}
