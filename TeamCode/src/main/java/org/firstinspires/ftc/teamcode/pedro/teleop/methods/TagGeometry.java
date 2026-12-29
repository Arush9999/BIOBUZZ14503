package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants;

/**
 * Hive AprilTag cluster layout for goal-center tx fit (Fig 9-15).
 */
@Config
public final class TagGeometry {

    private TagGeometry() {}

    public static double TAG_OUTER_IN = 6.5;
    public static double TAG_INNER_IN = 2.75;
    /** Cluster center → CELL opening along the face (+ = camera-right when upright). */
    public static double CLUSTER_TO_OPENING_IN = 0.0;
    /**
     * How far the sticker sits inward from the CELL opening plane toward field
     * center (inches). 0 = tags share the opening's field Y.
     */
    public static double FACE_INSET_IN = 0.0;
    /** Flip if tag IDs ascend right→left when the camera sees an upright cell. */
    public static boolean REVERSE_TAG_ORDER = false;
    public static double K_FALLBACK_DEG_PER_IN = 1.0;

    /** Lateral inches from cluster center for slot 0..3 (+ = camera-right). */
    public static double tagXFromCluster(int slot) {
        double x;
        switch (slot) {
            case 0:
                x = -TAG_OUTER_IN;
                break;
            case 1:
                x = -TAG_INNER_IN;
                break;
            case 2:
                x = TAG_INNER_IN;
                break;
            default:
                x = TAG_OUTER_IN;
                break;
        }
        return REVERSE_TAG_ORDER ? -x : x;
    }

    /** Lateral inches from CELL opening center for slot 0..3. */
    public static double tagXFromOpening(int slot) {
        return tagXFromCluster(slot) - CLUSTER_TO_OPENING_IN;
    }

    /** Slot 0..3 within its 4-tag cell, or -1 if not a BIOBUZZ hive tag. */
    public static int slotOf(int tagId) {
        if (tagId < 30 || tagId > 45) {
            return -1;
        }
        return (tagId - 30) % 4;
    }

    /**
     * Alliance cell index, or -1.
     * Red: 0 = scoring 30–33, 1 = audience 34–37.
     * Blue: 0 = audience 38–41, 1 = scoring 42–45.
     */
    public static int cellOf(int tagId, boolean redAlliance) {
        if (redAlliance) {
            if (tagId >= 30 && tagId <= 33) {
                return 0;
            }
            if (tagId >= 34 && tagId <= 37) {
                return 1;
            }
        } else {
            if (tagId >= 38 && tagId <= 41) {
                return 0;
            }
            if (tagId >= 42 && tagId <= 45) {
                return 1;
            }
        }
        return -1;
    }

    /** True for audience-side CELL (low Y opening). */
    public static boolean isAudienceCell(int tagId) {
        return tagId >= 34 && tagId <= 41;
    }

    /**
     * Pedro-field XY of a printed tag center from the known CELL opening.
     * Audience face: robot looks +Y; camera-right = +X.
     * Scoring face: robot looks −Y; camera-right = −X.
     */
    public static double[] tagFieldXy(int tagId, boolean redAlliance) {
        int slot = slotOf(tagId);
        if (slot < 0 || cellOf(tagId, redAlliance) < 0) {
            return null;
        }

        boolean audience = isAudienceCell(tagId);
        double openingX = redAlliance ? Constants.RED_GOAL_X : Constants.BLUE_GOAL_X;
        double openingY = audience ? Constants.AUDIENCE_GOAL_Y : Constants.SCORING_GOAL_Y;
        double faceSign = audience ? 1.0 : -1.0;
        double lateral = faceSign * tagXFromOpening(slot);
        double inset = faceSign * FACE_INSET_IN;
        return new double[]{openingX + lateral, openingY + inset};
    }

    /** Pedro-field XY of a cell opening. Cell index matches {@link #cellOf}. */
    public static double[] openingFieldXy(int cell, boolean redAlliance) {
        if (cell < 0 || cell > 1) {
            return null;
        }
        boolean audience = redAlliance ? cell == 1 : cell == 0;
        double openingX = redAlliance ? Constants.RED_GOAL_X : Constants.BLUE_GOAL_X;
        double openingY = audience ? Constants.AUDIENCE_GOAL_Y : Constants.SCORING_GOAL_Y;
        return new double[]{openingX, openingY};
    }

    /**
     * Least-squares {@code tx = center + k * xInches}.
     * Returns CELL-opening tx after applying {@link #CLUSTER_TO_OPENING_IN}.
     */
    public static double fitCenterTx(int[] slots, double[] txs, int n, double lastK, double[] outK) {
        if (n <= 0) {
            return Double.NaN;
        }

        double sumX = 0;
        double sumT = 0;
        double[] xs = new double[n];
        for (int i = 0; i < n; i++) {
            xs[i] = tagXFromCluster(slots[i]);
            sumX += xs[i];
            sumT += txs[i];
        }

        double meanX = sumX / n;
        double meanT = sumT / n;
        double k = Double.isFinite(lastK) ? lastK : K_FALLBACK_DEG_PER_IN;

        if (n >= 2) {
            double sxx = 0;
            double sxt = 0;
            for (int i = 0; i < n; i++) {
                double dx = xs[i] - meanX;
                sxx += dx * dx;
                sxt += dx * (txs[i] - meanT);
            }
            if (sxx > 1.0) {
                double fitK = sxt / sxx;
                if (fitK > 0.05 && fitK < 10.0) {
                    k = Double.isFinite(lastK) ? 0.7 * lastK + 0.3 * fitK : fitK;
                }
            }
        }

        if (outK != null && outK.length > 0) {
            outK[0] = k;
        }
        return (meanT - k * meanX) + k * CLUSTER_TO_OPENING_IN;
    }
}
