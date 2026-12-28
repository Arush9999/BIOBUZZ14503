package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import com.acmerobotics.dashboard.config.Config;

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
