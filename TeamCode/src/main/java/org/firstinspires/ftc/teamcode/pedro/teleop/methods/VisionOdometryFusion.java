package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants;

/**
 * Asynchronous Kalman fusion of PedroPathing odometry (predict) and Limelight
 * vision (update). Call {@link #update} once per loop after
 * {@code follower.update()}.
 *
 * Vision measurement prefers BIOBUZZ hive-tag geometry: each printed tag's
 * known field XY = CELL opening + Fig 9-15 lateral offset (±2.75 / ±6.5 in)
 * via {@link LimelightVision#estimatePedroPoseFromHiveTags}. Falls back to
 * MegaTag2 botpose when no upright alliance tags are usable.
 *
 * Heading stays on Pinpoint / Pedro. Only X/Y are corrected.
 */
public class VisionOdometryFusion {

    private final LimelightVision vision;
    private final Follower follower;

    private PoseKalmanFilter filterX;
    private PoseKalmanFilter filterY;

    private double lastOdoX = Double.NaN;
    private double lastOdoY = Double.NaN;
    private long lastNs = 0L;

    private boolean enabled = Constants.POSE_FUSION_ENABLED;
    private int rejectStreak = 0;
    private int accepted = 0;
    private int rejected = 0;
    private int resets = 0;

    private double lastVisionX = Double.NaN;
    private double lastVisionY = Double.NaN;
    private double lastInnovX = Double.NaN;
    private double lastInnovY = Double.NaN;
    private double lastRangeIn = Double.NaN;
    private int lastTagCount = 0;
    private boolean lastUsedHiveGeometry = false;
    private String status = "INIT";

    public VisionOdometryFusion(LimelightVision vision, Follower follower) {
        this.vision = vision;
        this.follower = follower;
        Pose pose = follower.pose();
        filterX = new PoseKalmanFilter(pose.x(), Constants.KF_P0, Constants.KF_P_MAX);
        filterY = new PoseKalmanFilter(pose.y(), Constants.KF_P0, Constants.KF_P_MAX);
        lastOdoX = pose.x();
        lastOdoY = pose.y();
    }

    public void setEnabled(boolean enabled) {
        this.enabled = enabled;
        if (!enabled) {
            status = "OFF";
        }
    }

    public boolean isEnabled() {
        return enabled;
    }

    /** Re-seed filters from the current Pedro pose (call after manual pose reset). */
    public void resetToOdometry() {
        Pose pose = follower.pose();
        filterX.reset(pose.x());
        filterY.reset(pose.y());
        lastOdoX = pose.x();
        lastOdoY = pose.y();
        rejectStreak = 0;
        lastInnovX = Double.NaN;
        lastInnovY = Double.NaN;
        status = "RESET";
    }

    /**
     * One fusion cycle:
     * <ol>
     *   <li>Feed Pedro yaw into MegaTag2</li>
     *   <li>Poll Limelight</li>
     *   <li>Predict along odometry deltas</li>
     *   <li>Update from a fresh MegaTag pose when gates pass</li>
     *   <li>Write fused X/Y back into the follower (heading unchanged)</li>
     * </ol>
     */
    public void update() {
        Pose odo = follower.pose();
        double headingDeg = Math.toDegrees(odo.heading());

        vision.feedRobotOrientation(headingDeg);
        vision.update();

        long nowNs = System.nanoTime();
        double dtSec = lastNs == 0L ? 0.02 : Math.max(1e-4, (nowNs - lastNs) / 1.0e9);
        lastNs = nowNs;

        double dx = Double.isFinite(lastOdoX) ? odo.x() - lastOdoX : 0.0;
        double dy = Double.isFinite(lastOdoY) ? odo.y() - lastOdoY : 0.0;
        double dist = Math.hypot(dx, dy);
        double speed = dist / dtSec;

        double q = Constants.KF_Q_PER_SEC * dtSec + Constants.KF_Q_PER_IN * dist;
        filterX.predict(dx, q);
        filterY.predict(dy, q);
        lastOdoX = odo.x();
        lastOdoY = odo.y();

        if (!enabled || !Constants.POSE_FUSION_ENABLED) {
            status = "OFF";
            return;
        }

        if (!vision.hasValidFrame() || !vision.hasNewFrame()) {
            status = vision.hasValidFrame() ? "NO NEW FRAME" : "NO VISION";
            return;
        }

        LimelightVision.PedroPose visionPose = null;
        lastUsedHiveGeometry = false;
        if (Constants.USE_HIVE_TAG_GEOMETRY || Constants.KF_USE_HIVE_TAG_GEOMETRY) {
            visionPose = vision.estimatePedroPoseFromHiveTags(headingDeg);
            lastUsedHiveGeometry = visionPose != null;
        }
        if (visionPose == null) {
            visionPose = vision.getBotposePedroInches();
        }
        if (visionPose == null || visionPose.tagCount < Constants.KF_MIN_TAGS) {
            status = "NO VISION POSE";
            return;
        }

        lastVisionX = visionPose.x;
        lastVisionY = visionPose.y;
        lastTagCount = visionPose.tagCount;
        lastRangeIn = vision.averageTagRangeInches();

        double jump = Math.hypot(visionPose.x - odo.x(), visionPose.y - odo.y());
        if (jump > Constants.KF_MAX_JUMP_IN) {
            rejected++;
            rejectStreak++;
            lastInnovX = visionPose.x - filterX.getEstimate();
            lastInnovY = visionPose.y - filterY.getEstimate();
            status = "JUMP";
            maybeHardReset(visionPose, headingDeg);
            return;
        }

        if (speed > Constants.KF_MAX_SPEED_IN_S) {
            status = "TOO FAST";
            return;
        }

        double r = measurementNoise(visionPose.tagCount, lastRangeIn);
        double gateX = Math.max(Constants.KF_GATE_MIN_IN,
                Constants.KF_GATE_SIGMAS * Math.sqrt(filterX.getVariance() + r));
        double gateY = Math.max(Constants.KF_GATE_MIN_IN,
                Constants.KF_GATE_SIGMAS * Math.sqrt(filterY.getVariance() + r));

        double rawInnovX = visionPose.x - filterX.getEstimate();
        double rawInnovY = visionPose.y - filterY.getEstimate();
        lastInnovX = rawInnovX;
        lastInnovY = rawInnovY;

        boolean pass = Math.abs(rawInnovX) <= gateX && Math.abs(rawInnovY) <= gateY;
        if (pass) {
            filterX.update(visionPose.x, r, Double.POSITIVE_INFINITY);
            filterY.update(visionPose.y, r, Double.POSITIVE_INFINITY);
            rejectStreak = 0;
            accepted++;
            status = "FUSED";
            writePose(headingDeg);
        } else {
            rejected++;
            rejectStreak++;
            status = "GATED";
            maybeHardReset(visionPose, headingDeg);
        }
    }

    private void maybeHardReset(LimelightVision.PedroPose visionPose, double headingDeg) {
        if (rejectStreak < Constants.KF_REJECT_RESET_FRAMES) {
            return;
        }
        // Vision consistent against a drifted odometry — snap to camera.
        filterX = new PoseKalmanFilter(visionPose.x, Constants.KF_P_RESET, Constants.KF_P_MAX);
        filterY = new PoseKalmanFilter(visionPose.y, Constants.KF_P_RESET, Constants.KF_P_MAX);
        rejectStreak = 0;
        resets++;
        status = "HARD RESET";
        writePose(headingDeg);
    }

    /** Push fused X/Y into Pedro; keep Pinpoint heading. */
    private void writePose(double headingDeg) {
        double x = filterX.getEstimate();
        double y = filterY.getEstimate();
        follower.setPose(PoseFactory.degrees().of(x, y, headingDeg));
        lastOdoX = x;
        lastOdoY = y;
    }

    private static double measurementNoise(int tagCount, double rangeIn) {
        double r;
        if (tagCount >= 3) {
            r = Constants.KF_R_3PLUS;
        } else if (tagCount == 2) {
            r = Constants.KF_R_2;
        } else {
            r = Constants.KF_R_1;
        }
        // Farther tags → noisier depth; scale gently with range.
        if (Double.isFinite(rangeIn) && rangeIn > 40.0) {
            r *= (rangeIn / 40.0);
        }
        return r;
    }

    public String getStatus() {
        return status;
    }

    public int getAccepted() {
        return accepted;
    }

    public int getRejected() {
        return rejected;
    }

    public int getResets() {
        return resets;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addLine("----- POSE KALMAN -----");
        telemetry.addData("Fusion", "%s | %s", enabled && Constants.POSE_FUSION_ENABLED ? "ON" : "OFF", status);
        telemetry.addData("Est XY", "%.1f, %.1f  σ=%.1f,%.1f",
                filterX.getEstimate(), filterY.getEstimate(),
                filterX.getSigma(), filterY.getSigma());
        telemetry.addData("Vision XY", "%.1f, %.1f  tags=%d (%s)",
                lastVisionX, lastVisionY, lastTagCount,
                lastUsedHiveGeometry ? "hive+offsets" : "megatag");
        telemetry.addData("Innov XY", "%.1f, %.1f", lastInnovX, lastInnovY);
        telemetry.addData("Range in", lastRangeIn);
        telemetry.addData("Tag outer/inner", "%.2f / %.2f in",
                TagGeometry.TAG_OUTER_IN, TagGeometry.TAG_INNER_IN);
        telemetry.addData("Acc / rej / reset", "%d / %d / %d", accepted, rejected, resets);
    }
}
