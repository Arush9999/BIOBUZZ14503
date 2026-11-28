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
import org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants;

/**
 * Limelight AprilTag helper for alliance hive cells (4 tags each).
 * After a tip, only the upright cell is scorable — use {@link #getUprightCell()}.
 * Call {@link #update()} once per loop before reading tags / aiming.
 *
 * Also exposes MegaTag2 field pose for Kalman fusion with PedroPathing odometry
 * ({@link #feedRobotOrientation}, {@link #getBotposePedroInches}).
 */
public class LimelightVision {

    private static final int PIPELINE = 0;
    private static final int POLL_RATE = 100;
    private static final long STALE_MS = 100;
    private static final double TX_TOLERANCE = 1.0;
    /** |roll| below this (deg) ⇒ tag reads right-side up (scorable cell). */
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

    /**
     * Feed Pedro heading into MegaTag2. Pedro degrees → Limelight yaw via
     * {@link Constants#LL_YAW_OFFSET_DEG} (Dashboard-tunable).
     */
    public void feedRobotOrientation(double pedroHeadingDeg) {
        double llYaw = normalizeDeg(pedroHeadingDeg + Constants.LL_YAW_OFFSET_DEG);
        limelight.updateRobotOrientation(llYaw);
    }

    public void start() {
        limelight.start();
    }

    public void stop() {
        limelight.stop();
    }

    public void setAlliance(boolean redAlliance) {
        this.redAlliance = redAlliance;
        validFrame = false;
        newFrame = false;
        visibleTags[0] = 0;
        visibleTags[1] = 0;
        cellUpright[0] = 0;
        cellUpright[1] = 0;
    }

    public boolean isRedAlliance() {
        return redAlliance;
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

    /**
     * Scorable (upright) cell for this alliance, or -1.
     * After a tip the other cell becomes upright — no fixed side preference.
     */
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

    public boolean isCellUpright(int cell) {
        return cell >= 0 && cell < 2 && cellUpright[cell] > 0;
    }

    /**
     * Collect upright-cell tags as (slot 0..3, tx). Returns how many were written
     * into the output arrays (max 4). Used by hive line-fit aim.
     */
    public int collectUprightTagTx(int cell, int[] outSlot, double[] outTx) {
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

    /**
     * Goal-center bearing (deg): inch-based cluster fit through visible tags
     * ({@link TagGeometry}, manual Fig 9-15). Works with ≥2 tags even if one
     * side is blocked. Falls back to a single tag's tx when only one is visible.
     */
    public double uprightGoalCenterTx(int cell) {
        int n = collectUprightTagTx(cell, fitSlots, fitTx);
        if (n == 0) {
            return Double.NaN;
        }
        // Inch-based cluster fit (HiveTurretAim / manual Fig 9-15). Falls back
        // to slot midpoint when only one tag is visible.
        if (n == 1) {
            return fitTx[0];
        }
        double center = TagGeometry.fitCenterTx(fitSlots, fitTx, n, lastFitK, fitKOut);
        if (Double.isFinite(fitKOut[0])) {
            lastFitK = fitKOut[0];
        }
        return center;
    }

    /** Last deg/inch scale from {@link #uprightGoalCenterTx}, or NaN. */
    public double getLastFitK() {
        return lastFitK;
    }

    /**
     * MegaTag2 robot pose converted into PedroPathing field inches
     * (corner origin). Returns null when unavailable.
     *
     * Call {@link #feedRobotOrientation} before {@link #update} each loop.
     * Prefer {@link #estimatePedroPoseFromHiveTags} for BIOBUZZ — MegaTag does
     * not apply Fig 9-15 tag-to-opening offsets unless the Limelight fmap does.
     */
    public PedroPose getBotposePedroInches() {
        if (!validFrame || result == null) {
            return null;
        }
        Pose3D botpose = result.getBotpose_MT2();
        if (botpose == null) {
            botpose = result.getBotpose();
        }
        if (botpose == null || botpose.getPosition() == null) {
            return null;
        }

        Position p = botpose.getPosition().toUnit(DistanceUnit.INCH);
        double pedroX = p.x + Constants.LL_FIELD_ORIGIN_OFFSET_IN;
        double pedroY = p.y + Constants.LL_FIELD_ORIGIN_OFFSET_IN;

        double yawDeg = Double.NaN;
        YawPitchRollAngles orientation = botpose.getOrientation();
        if (orientation != null) {
            // Undo the offset we fed into MegaTag2 so heading is Pedro-frame.
            yawDeg = normalizeDeg(
                    orientation.getYaw(AngleUnit.DEGREES) - Constants.LL_YAW_OFFSET_DEG);
        }

        int tagCount = 0;
        if (result.getFiducialResults() != null) {
            tagCount = result.getFiducialResults().size();
        }
        return new PedroPose(pedroX, pedroY, yawDeg, tagCount);
    }

    /**
     * Robot Pedro XY from upright alliance hive tags, applying BIOBUZZ Fig 9-15
     * offsets from each printed tag center to the CELL opening.
     *
     * For every visible upright-cell tag: known tag field XY (opening + lateral
     * offset + face inset) minus the camera→tag vector (Limelight X=right,
     * Z=forward) rotated by {@code pedroHeadingDeg}, minus camera mount offset.
     */
    public PedroPose estimatePedroPoseFromHiveTags(double pedroHeadingDeg) {
        if (!validFrame || result == null) {
            return null;
        }
        int cell = getUprightCell();
        if (cell < 0) {
            return null;
        }

        double headingRad = Math.toRadians(pedroHeadingDeg);
        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);

        double sumX = 0;
        double sumY = 0;
        int n = 0;

        int[] ids = cells()[cell];
        for (int slot = 0; slot < ids.length; slot++) {
            LLResultTypes.FiducialResult tag = findTag(ids[slot]);
            if (tag == null) {
                continue;
            }
            if (!tagLooksUpright(tag) && visibleTags[cell] >= 2) {
                continue;
            }

            double[] tagXy = TagGeometry.tagFieldXy(ids[slot], redAlliance);
            if (tagXy == null) {
                continue;
            }

            Pose3D camPose = tag.getTargetPoseCameraSpace();
            if (camPose == null || camPose.getPosition() == null) {
                continue;
            }
            Position p = camPose.getPosition().toUnit(DistanceUnit.INCH);
            // Limelight camera frame: +X right, +Y down, +Z along optical axis.
            double forward = p.z;
            double right = p.x;
            if (forward < 2.0) {
                continue;
            }

            // cam→tag in field frame (Pedro θ CCW from +X).
            double camToTagX = forward * cos + right * sin;
            double camToTagY = forward * sin - right * cos;

            // Camera origin in field = tag − cam→tag.
            double camFieldX = tagXy[0] - camToTagX;
            double camFieldY = tagXy[1] - camToTagY;

            // Robot center = camera − R(θ)·cameraMount(forward, right).
            double mountFwd = Constants.LL_CAMERA_FORWARD_IN;
            double mountRight = Constants.LL_CAMERA_RIGHT_IN;
            double robotX = camFieldX - (mountFwd * cos + mountRight * sin);
            double robotY = camFieldY - (mountFwd * sin - mountRight * cos);

            sumX += robotX;
            sumY += robotY;
            n++;
        }

        if (n == 0) {
            return null;
        }
        return new PedroPose(sumX / n, sumY / n, pedroHeadingDeg, n);
    }

    /**
     * Best available vision pose for Kalman: hive-tag geometry (with offsets)
     * when enabled and visible, else MegaTag2 botpose.
     */
    public PedroPose getVisionPosePedro(double pedroHeadingDeg) {
        if (Constants.KF_USE_HIVE_TAG_GEOMETRY) {
            PedroPose hive = estimatePedroPoseFromHiveTags(pedroHeadingDeg);
            if (hive != null) {
                return hive;
            }
        }
        return getBotposePedroInches();
    }

    /** Average camera-space range (inches) across all visible fiducials, or NaN. */
    public double averageTagRangeInches() {
        if (!validFrame || result == null || result.getFiducialResults() == null) {
            return Double.NaN;
        }
        double sum = 0;
        int n = 0;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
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

    public LLResult getResult() {
        return result;
    }

    /** Field pose in Pedro inches (corner origin). */
    public static final class PedroPose {
        public final double x;
        public final double y;
        public final double headingDeg;
        public final int tagCount;

        public PedroPose(double x, double y, double headingDeg, int tagCount) {
            this.x = x;
            this.y = y;
            this.headingDeg = headingDeg;
            this.tagCount = tagCount;
        }
    }

    private static double normalizeDeg(double deg) {
        while (deg > 180.0) {
            deg -= 360.0;
        }
        while (deg < -180.0) {
            deg += 360.0;
        }
        return deg;
    }

    public double averageUprightTx(int cell) {
        return uprightGoalCenterTx(cell);
    }

    /**
     * Average camera-space range (inches) to visible upright-cell tags, or NaN.
     * Used to scale aim deadband with distance.
     */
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

    /**
     * Classify cell orientation without a reference pose:
     * tag IDs increase left→right when upright; decrease when upside-down.
     * Falls back to pose roll when only one tag is visible.
     *
     * @return +1 upright, -1 upside-down, 0 unknown
     */
    private int classifyUpright(int cell) {
        if (visibleTags[cell] <= 0) {
            return 0;
        }

        int[] ids = cells()[cell];
        // Collect (id, tx) for visible tags.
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
            // Sort by tx ascending (left → right in image; Limelight +tx = right).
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

        // Single tag (or tied order): use camera-space roll if available.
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

    public boolean hasValidFrame() {
        return validFrame;
    }

    public boolean hasNewFrame() {
        return newFrame;
    }

    public double getFrameTimestamp() {
        return validFrame ? lastTimestamp : Double.NaN;
    }

    public long getStalenessMs() {
        if (!validFrame || result == null) {
            return Long.MAX_VALUE;
        }
        return result.getStaleness();
    }

    /**
     * True if this frame was (approximately) captured at or after {@code wallTimeMs}.
     * Uses {@code now - staleness} so buffered frames from during a turret move are rejected.
     */
    public boolean isFrameCapturedAfter(long wallTimeMs) {
        if (!validFrame || result == null) {
            return false;
        }
        long captureApproxMs = System.currentTimeMillis() - result.getStaleness();
        return captureApproxMs >= wallTimeMs;
    }

    /**
     * How old the current frame is (ms): staleness + capture + targeting latency.
     * Used to look up turret/odometry state at capture time for hybrid aim.
     */
    public long getFrameAgeMs() {
        if (!validFrame || result == null) {
            return Long.MAX_VALUE;
        }
        return result.getStaleness()
                + Math.round(result.getCaptureLatency())
                + Math.round(result.getTargetingLatency());
    }

    /** Approximate wall-clock capture time for the current frame. */
    public long getCaptureWallTimeMs() {
        if (!validFrame || result == null) {
            return 0L;
        }
        return System.currentTimeMillis() - getFrameAgeMs();
    }

    public boolean hasAllianceTags() {
        return validFrame && (visibleTags[0] > 0 || visibleTags[1] > 0);
    }

    public int getVisibleTagCount(int cell) {
        if (cell < 0 || cell >= 2) {
            return 0;
        }
        return visibleTags[cell];
    }

    public boolean isCellFullyVisible(int cell) {
        return getVisibleTagCount(cell) == 4;
    }

    public boolean onTarget(int tagID) {
        double tx = readTx(tagID);
        return Double.isFinite(tx) && Math.abs(tx) <= TX_TOLERANCE;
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