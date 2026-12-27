package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/**
 * Limelight AprilTag helper for alliance hive cells (4 tags each).
 * After a tip, only the upright cell is scorable — use {@link #getUprightCell()}.
 * Call {@link #update()} once per loop before reading tags / aiming.
 */
public class LimelightVision {

    private static final int PIPELINE = 0;
    private static final int POLL_RATE = 100;
    private static final long STALE_MS = 100;
    private static final double UPRIGHT_ROLL_DEG = 90.0;

    private static final int[][] RED_CELLS = {
            {30, 31, 32, 33},
            {34, 35, 36, 37}
    };
    private static final int[][] BLUE_CELLS = {
            {38, 39, 40, 41},
            {42, 43, 44, 45}
    };

    private final Limelight3A limelight;

    private boolean redAlliance;
    private boolean validFrame = false;
    private boolean newFrame = false;
    private double lastTimestamp = Double.NaN;
    private LLResult result;
    private final int[] visibleTags = new int[2];
    /** +1 upright, -1 upside-down, 0 unknown — for each cell. */
    private final int[] cellUpright = new int[2];

    private final int[] fitSlots = new int[4];
    private final double[] fitTx = new double[4];
    private final double[] fitKOut = new double[1];
    private double lastFitK = Double.NaN;

    public LimelightVision(HardwareMap hardwareMap, boolean redAlliance) {
        this.redAlliance = redAlliance;
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(POLL_RATE);
        limelight.pipelineSwitch(PIPELINE);
    }

    public void start() {
        limelight.start();
    }

    public void stop() {
        limelight.stop();
    }

    private int[][] cells() {
        return redAlliance ? RED_CELLS : BLUE_CELLS;
    }

    /** Cell index for an alliance AprilTag, or -1 if not ours. */
    private int getCell(int id) {
        int[][] cells = cells();
        for (int i = 0; i < cells.length; i++) {
            for (int tagID : cells[i]) {
                if (id == tagID) {
                    return i;
                }
            }
        }
        return -1;
    }

    public void update() {
        result = limelight.getLatestResult();
        validFrame = false;
        newFrame = false;
        visibleTags[0] = 0;
        visibleTags[1] = 0;
        cellUpright[0] = 0;
        cellUpright[1] = 0;

        if (result == null || !result.isValid() || result.getStaleness() > STALE_MS) {
            return;
        }

        validFrame = true;
        double timestamp = result.getTimestamp();
        newFrame = timestamp != lastTimestamp;
        lastTimestamp = timestamp;

        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int cell = getCell(tag.getFiducialId());
            if (cell >= 0) {
                visibleTags[cell]++;
            }
        }

        cellUpright[0] = classifyUpright(0);
        cellUpright[1] = classifyUpright(1);
    }

    /** Scorable (upright) cell for this alliance, or -1. */
    public int getUprightCell() {
        if (!validFrame) {
            return -1;
        }
        boolean u0 = cellUpright[0] > 0 && visibleTags[0] > 0;
        boolean u1 = cellUpright[1] > 0 && visibleTags[1] > 0;
        if (u0 && u1) {
            return visibleTags[1] > visibleTags[0] ? 1 : 0;
        }
        if (u0) {
            return 0;
        }
        if (u1) {
            return 1;
        }
        return -1;
    }

    private int collectUprightTagTx(int cell, int[] outSlot, double[] outTx) {
        if (!validFrame || cell < 0 || cell >= 2 || cellUpright[cell] <= 0) {
            return 0;
        }
        if (outSlot == null || outTx == null) {
            return 0;
        }
        int[] ids = cells()[cell];
        int n = 0;
        for (int slot = 0; slot < ids.length; slot++) {
            LLResultTypes.FiducialResult tag = findTag(ids[slot]);
            if (tag == null) {
                continue;
            }
            if (!tagLooksUpright(tag) && visibleTags[cell] >= 2) {
                continue;
            }
            if (n >= outSlot.length || n >= outTx.length) {
                break;
            }
            outSlot[n] = slot;
            outTx[n] = tag.getTargetXDegrees();
            n++;
        }
        return n;
    }

    /** Goal-center bearing (deg) via {@link TagGeometry} cluster fit; single-tag fallback. */
    public double uprightGoalCenterTx(int cell) {
        int n = collectUprightTagTx(cell, fitSlots, fitTx);
        if (n == 0) {
            return Double.NaN;
        }
        if (n == 1) {
            return fitTx[0];
        }
        double center = TagGeometry.fitCenterTx(fitSlots, fitTx, n, lastFitK, fitKOut);
        if (Double.isFinite(fitKOut[0])) {
            lastFitK = fitKOut[0];
        }
        return center;
    }

    /** Average camera-space range (inches) to visible upright-cell tags, or NaN. */
    public double uprightRangeInches(int cell) {
        if (!validFrame || cell < 0 || cell >= 2 || cellUpright[cell] <= 0) {
            return Double.NaN;
        }
        int[] ids = cells()[cell];
        double sum = 0;
        int n = 0;
        for (int id : ids) {
            LLResultTypes.FiducialResult tag = findTag(id);
            if (tag == null) {
                continue;
            }
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null || pose.getPosition() == null) {
                continue;
            }
            Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
            double inches = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            if (inches > 2.0) {
                sum += inches;
                n++;
            }
        }
        return n == 0 ? Double.NaN : sum / n;
    }

    /** @return +1 upright, -1 upside-down, 0 unknown */
    private int classifyUpright(int cell) {
        if (visibleTags[cell] <= 0) {
            return 0;
        }

        int[] ids = cells()[cell];
        int count = 0;
        int[] seenIds = new int[4];
        double[] seenTx = new double[4];
        for (int id : ids) {
            LLResultTypes.FiducialResult tag = findTag(id);
            if (tag == null) {
                continue;
            }
            seenIds[count] = id;
            seenTx[count] = tag.getTargetXDegrees();
            count++;
        }
        if (count == 0) {
            return 0;
        }

        if (count >= 2) {
            for (int i = 0; i < count - 1; i++) {
                for (int j = i + 1; j < count; j++) {
                    if (seenTx[j] < seenTx[i]) {
                        double t = seenTx[i];
                        seenTx[i] = seenTx[j];
                        seenTx[j] = t;
                        int id = seenIds[i];
                        seenIds[i] = seenIds[j];
                        seenIds[j] = id;
                    }
                }
            }
            int rising = 0;
            int falling = 0;
            for (int i = 1; i < count; i++) {
                if (seenIds[i] > seenIds[i - 1]) {
                    rising++;
                } else if (seenIds[i] < seenIds[i - 1]) {
                    falling++;
                }
            }
            if (rising > falling) {
                return 1;
            }
            if (falling > rising) {
                return -1;
            }
        }

        LLResultTypes.FiducialResult any = findTag(seenIds[0]);
        if (any != null && tagLooksUpright(any)) {
            return 1;
        }
        if (any != null && tagLooksUpsideDown(any)) {
            return -1;
        }
        return 0;
    }

    private boolean tagLooksUpright(LLResultTypes.FiducialResult tag) {
        Double roll = readRollDeg(tag);
        return roll != null && Math.abs(roll) < UPRIGHT_ROLL_DEG;
    }

    private boolean tagLooksUpsideDown(LLResultTypes.FiducialResult tag) {
        Double roll = readRollDeg(tag);
        return roll != null && Math.abs(roll) >= UPRIGHT_ROLL_DEG;
    }

    private Double readRollDeg(LLResultTypes.FiducialResult tag) {
        Pose3D pose = tag.getTargetPoseCameraSpace();
        if (pose == null) {
            return null;
        }
        YawPitchRollAngles orientation = pose.getOrientation();
        if (orientation == null) {
            return null;
        }
        return orientation.getRoll(AngleUnit.DEGREES);
    }

    private LLResultTypes.FiducialResult findTag(int tagID) {
        if (!validFrame || getCell(tagID) < 0) {
            return null;
        }
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (tag.getFiducialId() == tagID) {
                return tag;
            }
        }
        return null;
    }

    // ---- Restored for HiveTurretAim / Hive (aditi-local) ----
    public boolean isRedAlliance() {
        return redAlliance;
    }

    public double readTx(int tagID) {
        LLResultTypes.FiducialResult tag = findTag(tagID);
        return tag == null ? Double.NaN : tag.getTargetXDegrees();
    }

    public double readTy(int tagID) {
        LLResultTypes.FiducialResult tag = findTag(tagID);
        return tag == null ? Double.NaN : tag.getTargetYDegrees();
    }

    public double readTa(int tagID) {
        LLResultTypes.FiducialResult tag = findTag(tagID);
        return tag == null ? Double.NaN : tag.getTargetArea();
    }

    public boolean hasAllianceTags() {
        return validFrame && (visibleTags[0] > 0 || visibleTags[1] > 0);
    }

    public boolean hasValidFrame() {
        return validFrame;
    }

    public boolean hasNewFrame() {
        return newFrame;
    }

    /** True if this frame was captured at/after {@code wallTimeMs} (rejects buffered frames). */
    public boolean isFrameCapturedAfter(long wallTimeMs) {
        if (!validFrame || result == null) {
            return false;
        }
        long captureApproxMs = System.currentTimeMillis() - result.getStaleness();
        return captureApproxMs >= wallTimeMs;
    }

    public int getVisibleTagCount(int cell) {
        if (cell < 0 || cell >= 2) {
            return 0;
        }
        return visibleTags[cell];
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Vision Alliance", redAlliance ? "RED" : "BLUE");
        telemetry.addData("Valid / new", "%s / %s", validFrame, newFrame);
        telemetry.addData("Upright cell", getUprightCell());
        telemetry.addData("Cell0 tags / up", "%d / %s",
                visibleTags[0], uprightLabel(cellUpright[0]));
        telemetry.addData("Cell1 tags / up", "%d / %s",
                visibleTags[1], uprightLabel(cellUpright[1]));

        if (result != null) {
            telemetry.addData("Frame Age (ms)", result.getStaleness());
        }
        if (!validFrame) {
            telemetry.addLine("Vision unavailable");
        }
    }

    private static String uprightLabel(int state) {
        if (state > 0) {
            return "UP";
        }
        if (state < 0) {
            return "DOWN";
        }
        return "?";
    }
}