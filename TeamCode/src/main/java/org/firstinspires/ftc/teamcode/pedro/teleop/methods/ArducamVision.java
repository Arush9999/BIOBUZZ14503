package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import android.util.Size;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseRaw;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants;

import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * Arducam OV9281 UVC AprilTag helper for alliance hive cells.
 * Readings: upright cell, goal-center tx, range.
 * Call {@link #update()} once per loop before reading tags / aiming.
 * <p>
 * Name the camera {@code Webcam 1} in the robot configuration. The portal streams
 * 1280×800 MJPEG, which is this camera's full-rate mode. BIOBUZZ cells arrive as
 * tag clusters; tx is Limelight-style degrees, positive when the target is to the right.
 */
@Config
public class ArducamVision {

    public static final String CAMERA_NAME = "Webcam 1";
    /** Fallback if the robot config still uses the sample name. */
    public static final String CAMERA_NAME_ALT = "Arducam";
    public static final int FRAME_WIDTH = 1280;
    public static final int FRAME_HEIGHT = 800;

    /**
     * 1280×800 intrinsics for a 70° horizontal field of view. The SDK has no
     * built-in calibration for this camera. Applied when the OpMode initializes.
     * fx = (width / 2) / tan(hfov / 2). Replace with a 3DF Zephyr calibration.
     */
    public static double FX = 914.0;
    public static double FY = 914.0;
    public static double CX = 640.0;
    public static double CY = 400.0;

    /** AprilTag decimation. Higher is faster and shorter-range. Applied live. */
    public static double DECIMATION = 2.0;
    /** Manual exposure in milliseconds. Short exposure keeps the global shutter sharp. */
    public static double EXPOSURE_MS = 4.0;
    /** Manual gain. Negative uses the camera's maximum. */
    public static double GAIN = -1.0;
    public static boolean LIVE_VIEW = true;

    private static final long STALE_MS = 100;
    private static final double UPRIGHT_ROLL_DEG = 90.0;
    private static final int CLUSTER_TAGS = 4;

    private static final int[][] RED_CELLS = {
            {30, 31, 32, 33},
            {34, 35, 36, 37}
    };
    private static final int[][] BLUE_CELLS = {
            {38, 39, 40, 41},
            {42, 43, 44, 45}
    };

    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;
    private boolean redAlliance;

    private boolean closed = false;
    private boolean validFrame = false;
    private boolean newFrame = false;
    private boolean haveCapture = false;
    private long captureNanos = 0L;
    private long staleMs = -1L;

    private boolean exposureOk = false;
    private int exposureTries = 0;
    private long appliedExposureMs = Long.MIN_VALUE;
    private int appliedGainRequest = Integer.MIN_VALUE;
    private int appliedGain = Integer.MIN_VALUE;
    private float appliedDecimation = Float.NaN;

    private List<AprilTagDetection> detections;

    private final int[] visibleTags = new int[2];
    /** +1 upright, -1 upside-down, 0 unknown — for each cell. */
    private final int[] cellUpright = new int[2];
    private final double[] cellTx = new double[2];
    private final double[] cellRange = new double[2];
    private final double[] cellCamForward = new double[2];
    private final double[] cellCamRight = new double[2];
    private final boolean[] cellHasCamPose = new boolean[2];

    private final int[] sightIds = new int[8];
    private final double[] sightTx = new double[8];
    private final double[] sightRange = new double[8];
    private final double[] sightRoll = new double[8];
    private final boolean[] sightHasRoll = new boolean[8];
    private final double[] sightCamForward = new double[8];
    private final double[] sightCamRight = new double[8];
    private final boolean[] sightHasCamPose = new boolean[8];
    private int sightCount = 0;

    private final int[] fitSlots = new int[4];
    private final double[] fitTx = new double[4];
    private final double[] fitKOut = new double[1];
    private final double[] aimOut = new double[2];
    private double lastFitK = Double.NaN;

    public ArducamVision(HardwareMap hardwareMap, boolean redAlliance) {
        this.redAlliance = redAlliance;

        aprilTag = new AprilTagProcessor.Builder()
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setLensIntrinsics(FX, FY, CX, CY)
                .setDrawAxes(false)
                .setDrawCubeProjection(false)
                .setDrawTagOutline(true)
                .setDrawTagID(true)
                .build();
        syncDecimation();
        // The processor starts with an empty buffer that is not a camera frame.
        aprilTag.getFreshDetections();

        visionPortal = new VisionPortal.Builder()
                .setCamera(resolveCamera(hardwareMap))
                .setCameraResolution(new Size(FRAME_WIDTH, FRAME_HEIGHT))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(LIVE_VIEW)
                .addProcessor(aprilTag)
                .build();
    }

    private static WebcamName resolveCamera(HardwareMap hardwareMap) {
        WebcamName named = hardwareMap.tryGet(WebcamName.class, CAMERA_NAME);
        if (named != null) {
            return named;
        }
        named = hardwareMap.tryGet(WebcamName.class, CAMERA_NAME_ALT);
        if (named != null) {
            return named;
        }
        return hardwareMap.get(WebcamName.class, CAMERA_NAME);
    }

    public void start() {
        if (closed) {
            return;
        }
        VisionPortal.CameraState state = visionPortal.getCameraState();
        if (state == VisionPortal.CameraState.CAMERA_DEVICE_READY
                || state == VisionPortal.CameraState.STOPPING_STREAM) {
            visionPortal.resumeStreaming();
        }
    }

    public void close() {
        if (closed) {
            return;
        }
        closed = true;
        visionPortal.close();
    }

    public void setRedAlliance(boolean redAlliance) {
        this.redAlliance = redAlliance;
    }

    /** Portal used for LiveView / Driver Station Camera Stream. */
    public VisionPortal getVisionPortal() {
        return visionPortal;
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
        if (closed) {
            validFrame = false;
            newFrame = false;
            return;
        }

        applyExposure();
        syncDecimation();

        List<AprilTagDetection> fresh = aprilTag.getFreshDetections();
        newFrame = fresh != null;
        if (newFrame) {
            detections = fresh;
            captureNanos = captureNanos(fresh);
            haveCapture = true;
        }

        validFrame = false;
        visibleTags[0] = 0;
        visibleTags[1] = 0;
        cellUpright[0] = 0;
        cellUpright[1] = 0;
        cellTx[0] = Double.NaN;
        cellTx[1] = Double.NaN;
        cellRange[0] = Double.NaN;
        cellRange[1] = Double.NaN;
        cellCamForward[0] = Double.NaN;
        cellCamForward[1] = Double.NaN;
        cellCamRight[0] = Double.NaN;
        cellCamRight[1] = Double.NaN;
        cellHasCamPose[0] = false;
        cellHasCamPose[1] = false;
        sightCount = 0;

        if (!haveCapture) {
            staleMs = -1L;
            return;
        }

        staleMs = (System.nanoTime() - captureNanos) / 1_000_000L;
        if (staleMs < 0 || staleMs > STALE_MS) {
            return;
        }

        validFrame = true;
        if (detections == null) {
            return;
        }

        boolean[] fromCluster = new boolean[2];
        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagClusterDetection) {
                takeCluster((AprilTagClusterDetection) detection, fromCluster);
            } else if (detection instanceof AprilTagSingleDetection) {
                takeSingle((AprilTagSingleDetection) detection);
            }
        }
        if (!fromCluster[0]) {
            solveSingles(0);
        }
        if (!fromCluster[1]) {
            solveSingles(1);
        }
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

    /** True when {@code cell} is visible and upright this frame. */
    public boolean isUprightCell(int cell) {
        return validFrame
                && cell >= 0
                && cell < 2
                && cellUpright[cell] > 0
                && visibleTags[cell] > 0;
    }

    /** Goal-center bearing (deg), positive to the right. NaN if that cell is not upright. */
    public double uprightGoalCenterTx(int cell) {
        if (!validFrame || cell < 0 || cell >= 2 || cellUpright[cell] <= 0) {
            return Double.NaN;
        }
        return cellTx[cell];
    }

    /** Camera-space range (inches) to the upright cell, or NaN. */
    public double uprightRangeInches(int cell) {
        if (!validFrame || cell < 0 || cell >= 2 || cellUpright[cell] <= 0) {
            return Double.NaN;
        }
        return cellRange[cell];
    }

    public boolean hasValidFrame() {
        return validFrame;
    }

    public boolean hasNewFrame() {
        return newFrame;
    }

    /** True if this frame was captured at/after {@code wallTimeMs} (rejects buffered frames). */
    public boolean isFrameCapturedAfter(long wallTimeMs) {
        if (!validFrame || !haveCapture) {
            return false;
        }
        long ageMs = (System.nanoTime() - captureNanos) / 1_000_000L;
        long captureApproxMs = System.currentTimeMillis() - ageMs;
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
        telemetry.addData("Camera", closed ? "CLOSED" : visionPortal.getCameraState());
        telemetry.addData("FPS", "%.1f", closed ? 0.0 : visionPortal.getFps());
        telemetry.addData("Valid / new", "%s / %s", validFrame, newFrame);
        telemetry.addData("Upright cell", getUprightCell());
        telemetry.addData("Cell0 tags / up", "%d / %s",
                visibleTags[0], uprightLabel(cellUpright[0]));
        telemetry.addData("Cell1 tags / up", "%d / %s",
                visibleTags[1], uprightLabel(cellUpright[1]));
        int upright = getUprightCell();
        if (upright >= 0) {
            telemetry.addData("Goal tx / range", "%.2f / %.1f",
                    cellTx[upright], cellRange[upright]);
        }
        if (haveCapture) {
            telemetry.addData("Frame Age (ms)", staleMs);
        }
        telemetry.addData("Exposure", exposureOk
                ? String.format("%d ms  gain %d", appliedExposureMs, appliedGain)
                : "auto");
        if (!validFrame) {
            telemetry.addLine("Vision unavailable");
        }
    }

    /** Lists every cluster / tag in the latest frame (for camera-stream tests). */
    public void addRawDetectionTelemetry(Telemetry telemetry) {
        if (detections == null || detections.isEmpty()) {
            telemetry.addLine("No AprilTags in last frame");
            return;
        }
        telemetry.addData("# detections", detections.size());
        int i = 0;
        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                String name = cluster.metadata != null ? cluster.metadata.shortName : "?";
                AprilTagPoseFtc pose = cluster.ftcPose;
                if (pose != null) {
                    telemetry.addData("C" + i, "%s %d%%  tx %.1f  rng %.1f  roll %.0f",
                            name, cluster.percentClusterFound,
                            -pose.bearing, pose.range, pose.roll);
                } else {
                    telemetry.addData("C" + i, "%s %d%%  (no pose)",
                            name, cluster.percentClusterFound);
                }
            } else if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;
                AprilTagPoseFtc pose = tag.ftcPose;
                if (pose != null) {
                    telemetry.addData("T" + i, "id %d  tx %.1f  rng %.1f  roll %.0f",
                            tag.id, -pose.bearing, pose.range, pose.roll);
                } else {
                    telemetry.addData("T" + i, "id %d  (no pose)", tag.id);
                }
            }
            i++;
        }
    }

    private void applyExposure() {
        long wantMs = Math.round(Math.max(0.0, EXPOSURE_MS));
        int wantGain = (int) Math.round(GAIN);
        if (wantMs != appliedExposureMs || wantGain != appliedGainRequest) {
            exposureOk = false;
            exposureTries = 0;
            appliedExposureMs = wantMs;
            appliedGainRequest = wantGain;
        }
        if (exposureOk || exposureTries >= 30) {
            return;
        }
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            return;
        }

        try {
            ExposureControl exposure = visionPortal.getCameraControl(ExposureControl.class);
            if (!exposure.isExposureSupported()
                    || !exposure.isModeSupported(ExposureControl.Mode.Manual)) {
                exposureTries = 30;
                return;
            }
            if (exposure.getMode() != ExposureControl.Mode.Manual) {
                exposure.setMode(ExposureControl.Mode.Manual);
                exposureTries++;
                return;
            }

            long minMs = exposure.getMinExposure(TimeUnit.MILLISECONDS);
            long maxMs = exposure.getMaxExposure(TimeUnit.MILLISECONDS);
            long ms = wantMs;
            if (maxMs > 0) {
                ms = Math.max(minMs, Math.min(maxMs, ms));
            }
            if (!exposure.setExposure(ms, TimeUnit.MILLISECONDS)) {
                exposureTries++;
                return;
            }

            GainControl gain = visionPortal.getCameraControl(GainControl.class);
            int minGain = gain.getMinGain();
            int maxGain = gain.getMaxGain();
            int g = wantGain < 0 ? maxGain : wantGain;
            g = Math.max(minGain, Math.min(maxGain, g));
            if (!gain.setGain(g)) {
                exposureTries++;
                return;
            }

            exposureOk = true;
            exposureTries = 0;
            appliedGain = g;
        } catch (RuntimeException ignored) {
            exposureTries++;
        }
    }

    private void syncDecimation() {
        float decimation = (float) Math.max(1.0, DECIMATION);
        if (decimation != appliedDecimation) {
            aprilTag.setDecimation(decimation);
            appliedDecimation = decimation;
        }
    }

    private static long captureNanos(List<AprilTagDetection> frame) {
        for (AprilTagDetection detection : frame) {
            if (detection.frameAcquisitionNanoTime != 0L) {
                return detection.frameAcquisitionNanoTime;
            }
        }
        return System.nanoTime();
    }

    private void takeCluster(AprilTagClusterDetection cluster, boolean[] fromCluster) {
        if (cluster.metadata == null) {
            return;
        }
        int cell = cellOfCluster(cluster.metadata.shortName);
        if (cell < 0) {
            return;
        }
        int count = cluster.percentClusterFound * CLUSTER_TAGS / 100;
        if (count <= 0) {
            return;
        }
        if (fromCluster[cell] && count < visibleTags[cell]) {
            return;
        }

        visibleTags[cell] = count;
        fromCluster[cell] = true;
        AprilTagPoseFtc pose = cluster.ftcPose;
        cellUpright[cell] = pose == null ? 0 : rollState(pose.roll);
        if (pose == null) {
            cellTx[cell] = Double.NaN;
            cellRange[cell] = Double.NaN;
            cellHasCamPose[cell] = false;
            return;
        }
        cellCamRight[cell] = pose.x;
        cellCamForward[cell] = pose.y;
        cellHasCamPose[cell] = pose.y > 2.0;

        double opening = TagGeometry.CLUSTER_TO_OPENING_IN;
        if (TagGeometry.REVERSE_TAG_ORDER) {
            opening = -opening;
        }
        if (readAim(cluster.rawPose, opening, aimOut)) {
            cellTx[cell] = aimOut[0];
            cellRange[cell] = aimOut[1] > 2.0 ? aimOut[1] : Double.NaN;
        } else {
            cellTx[cell] = -pose.bearing;
            double range = Math.sqrt(pose.x * pose.x + pose.y * pose.y + pose.z * pose.z);
            cellRange[cell] = range > 2.0 ? range : Double.NaN;
        }
    }

    /** Cell index from alliance tag-id tables, or -1. */
    private int cellOfCluster(String name) {
        if (name == null) {
            return -1;
        }
        if (redAlliance) {
            if (name.equals("RED SCORING")) {
                return 0;
            }
            if (name.equals("RED AUDIENCE")) {
                return 1;
            }
            return -1;
        }
        if (name.equals("BLUE AUDIENCE")) {
            return 0;
        }
        if (name.equals("BLUE SCORING")) {
            return 1;
        }
        return -1;
    }

    /**
     * Aim point in the cluster frame, shifted along +X by {@code openingIn}.
     * tx is positive to the right. Returns false when the raw pose is missing.
     */
    private static boolean readAim(AprilTagPoseRaw raw, double openingIn, double[] out) {
        if (raw == null || raw.R == null) {
            return false;
        }
        double camX = raw.R.get(0, 0) * openingIn + raw.x;
        double camY = raw.R.get(1, 0) * openingIn + raw.y;
        double camZ = raw.R.get(2, 0) * openingIn + raw.z;
        out[0] = Math.toDegrees(Math.atan2(camX, camZ));
        out[1] = Math.sqrt(camX * camX + camY * camY + camZ * camZ);
        return true;
    }

    private void takeSingle(AprilTagSingleDetection tag) {
        int cell = getCell(tag.id);
        if (cell < 0 || sightCount >= sightIds.length) {
            return;
        }
        AprilTagPoseFtc pose = tag.ftcPose;
        double tx;
        double range = Double.NaN;
        boolean hasRoll = false;
        double roll = 0.0;
        boolean hasCamPose = false;
        double camForward = Double.NaN;
        double camRight = Double.NaN;
        if (pose != null) {
            tx = -pose.bearing;
            range = Math.sqrt(pose.x * pose.x + pose.y * pose.y + pose.z * pose.z);
            hasRoll = true;
            roll = pose.roll;
            camRight = pose.x;
            camForward = pose.y;
            hasCamPose = pose.y > 2.0;
        } else if (tag.center != null && FX > 1.0) {
            tx = Math.toDegrees(Math.atan((tag.center.x - CX) / FX));
        } else {
            return;
        }
        int n = sightCount++;
        sightIds[n] = tag.id;
        sightTx[n] = tx;
        sightRange[n] = range;
        sightRoll[n] = roll;
        sightHasRoll[n] = hasRoll;
        sightCamForward[n] = camForward;
        sightCamRight[n] = camRight;
        sightHasCamPose[n] = hasCamPose;
    }

    /**
     * Robot Pedro XY from upright alliance hive tags.
     * Camera heading is robot heading plus turret facing (+left), because the
     * Arducam rides on the turret.
     */
    public PedroPose estimatePedroPoseFromHiveTags(double robotHeadingDeg, double turretFacingDeg) {
        if (!validFrame) {
            return null;
        }
        int cell = getUprightCell();
        if (cell < 0) {
            return null;
        }

        double cameraHeadingDeg = robotHeadingDeg + turretFacingDeg;
        double headingRad = Math.toRadians(cameraHeadingDeg);
        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);
        double robotRad = Math.toRadians(robotHeadingDeg);
        double robotCos = Math.cos(robotRad);
        double robotSin = Math.sin(robotRad);

        double sumX = 0;
        double sumY = 0;
        int n = 0;

        int[] ids = cells()[cell];
        for (int slot = 0; slot < ids.length; slot++) {
            int index = findSight(ids[slot]);
            if (index < 0 || !sightHasCamPose[index]) {
                continue;
            }
            if (!sightLooksUpright(index) && visibleTags[cell] >= 2) {
                continue;
            }
            double[] tagXy = TagGeometry.tagFieldXy(ids[slot], redAlliance);
            if (tagXy == null) {
                continue;
            }
            double[] robotXy = robotXyFromCamera(
                    tagXy[0], tagXy[1],
                    sightCamForward[index], sightCamRight[index],
                    cos, sin, robotCos, robotSin);
            if (robotXy == null) {
                continue;
            }
            sumX += robotXy[0];
            sumY += robotXy[1];
            n++;
        }

        if (n == 0 && cellHasCamPose[cell]) {
            double[] opening = TagGeometry.openingFieldXy(cell, redAlliance);
            if (opening != null) {
                double[] robotXy = robotXyFromCamera(
                        opening[0], opening[1],
                        cellCamForward[cell], cellCamRight[cell],
                        cos, sin, robotCos, robotSin);
                if (robotXy != null) {
                    return new PedroPose(robotXy[0], robotXy[1],
                            Math.max(1, visibleTags[cell]));
                }
            }
        }

        if (n == 0) {
            return null;
        }
        return new PedroPose(sumX / n, sumY / n, n);
    }

    public double averageTagRangeInches() {
        int cell = getUprightCell();
        return cell < 0 ? Double.NaN : uprightRangeInches(cell);
    }

    private static double[] robotXyFromCamera(
            double tagX, double tagY, double forward, double right,
            double camCos, double camSin, double robotCos, double robotSin) {
        if (!Double.isFinite(forward) || !Double.isFinite(right) || forward < 2.0) {
            return null;
        }
        // FTC camera frame: +X right, +Y forward. Pedro θ CCW from +X.
        double camToTagX = forward * camCos + right * camSin;
        double camToTagY = forward * camSin - right * camCos;
        double camFieldX = tagX - camToTagX;
        double camFieldY = tagY - camToTagY;
        double mountFwd = Constants.CAMERA_FORWARD_IN;
        double mountRight = Constants.CAMERA_RIGHT_IN;
        double robotX = camFieldX - (mountFwd * robotCos + mountRight * robotSin);
        double robotY = camFieldY - (mountFwd * robotSin - mountRight * robotCos);
        return new double[]{robotX, robotY};
    }

    /** Field pose in Pedro inches (corner origin). */
    public static final class PedroPose {
        public final double x;
        public final double y;
        public final int tagCount;

        public PedroPose(double x, double y, int tagCount) {
            this.x = x;
            this.y = y;
            this.tagCount = tagCount;
        }
    }

    /** Per-tag upright test and {@link TagGeometry} fit, used when tags are not clustered. */
    private void solveSingles(int cell) {
        int count = 0;
        for (int i = 0; i < sightCount; i++) {
            if (getCell(sightIds[i]) == cell) {
                count++;
            }
        }
        visibleTags[cell] = count;
        cellUpright[cell] = classifyUpright(cell);
        if (cellUpright[cell] <= 0) {
            return;
        }

        int n = collectUprightTagTx(cell);
        if (n == 0) {
            return;
        }
        if (n == 1) {
            cellTx[cell] = fitTx[0];
        } else {
            double center = TagGeometry.fitCenterTx(fitSlots, fitTx, n, lastFitK, fitKOut);
            if (Double.isFinite(fitKOut[0])) {
                lastFitK = fitKOut[0];
            }
            cellTx[cell] = center;
        }

        int[] ids = cells()[cell];
        double sum = 0;
        int rangeCount = 0;
        for (int id : ids) {
            int index = findSight(id);
            if (index < 0 || !Double.isFinite(sightRange[index]) || sightRange[index] <= 2.0) {
                continue;
            }
            if (!sightLooksUpright(index) && visibleTags[cell] >= 2) {
                continue;
            }
            sum += sightRange[index];
            rangeCount++;
        }
        cellRange[cell] = rangeCount == 0 ? Double.NaN : sum / rangeCount;
    }

    private int collectUprightTagTx(int cell) {
        int[] ids = cells()[cell];
        int n = 0;
        for (int slot = 0; slot < ids.length; slot++) {
            int index = findSight(ids[slot]);
            if (index < 0) {
                continue;
            }
            if (!sightLooksUpright(index) && visibleTags[cell] >= 2) {
                continue;
            }
            fitSlots[n] = slot;
            fitTx[n] = sightTx[index];
            n++;
        }
        return n;
    }

    /** @return +1 upright, -1 upside-down, 0 unknown */
    private int classifyUpright(int cell) {
        if (visibleTags[cell] <= 0) {
            return 0;
        }

        int count = 0;
        int[] seenIds = new int[4];
        double[] seenTx = new double[4];
        for (int i = 0; i < sightCount; i++) {
            if (getCell(sightIds[i]) != cell || count >= seenIds.length) {
                continue;
            }
            seenIds[count] = sightIds[i];
            seenTx[count] = sightTx[i];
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

        int index = findSight(seenIds[0]);
        if (index >= 0 && sightLooksUpright(index)) {
            return 1;
        }
        if (index >= 0 && sightLooksUpsideDown(index)) {
            return -1;
        }
        return 0;
    }

    private int findSight(int tagID) {
        for (int i = 0; i < sightCount; i++) {
            if (sightIds[i] == tagID) {
                return i;
            }
        }
        return -1;
    }

    private boolean sightLooksUpright(int index) {
        return sightHasRoll[index] && Math.abs(sightRoll[index]) < UPRIGHT_ROLL_DEG;
    }

    private boolean sightLooksUpsideDown(int index) {
        return sightHasRoll[index] && Math.abs(sightRoll[index]) >= UPRIGHT_ROLL_DEG;
    }

    /** @return +1 upright, -1 upside-down, 0 unknown */
    private static int rollState(double rollDeg) {
        if (!Double.isFinite(rollDeg)) {
            return 0;
        }
        double roll = rollDeg % 360.0;
        if (roll > 180.0) {
            roll -= 360.0;
        } else if (roll < -180.0) {
            roll += 360.0;
        }
        return Math.abs(roll) < UPRIGHT_ROLL_DEG ? 1 : -1;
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
