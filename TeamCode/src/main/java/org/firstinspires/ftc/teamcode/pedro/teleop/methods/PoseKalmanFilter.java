package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

/**
 * Scalar Kalman filter used for one pose axis (x or y).
 *
 * Predict grows uncertainty while dead-reckoning; update pulls toward a vision
 * measurement with gain {@code K = P / (P + R)}.
 */
public final class PoseKalmanFilter {

    private double estimate;
    private double p;
    private final double p0;
    private final double pMax;

    public PoseKalmanFilter(double initial, double p0, double pMax) {
        this.estimate = initial;
        this.p0 = p0;
        this.pMax = pMax;
        this.p = p0;
    }

    public void reset(double value) {
        estimate = value;
        p = p0;
    }

    /** Motion model: follow odometry delta and grow process noise. */
    public void predict(double odometryDelta, double processNoise) {
        estimate += odometryDelta;
        p = Math.min(p + Math.max(0.0, processNoise), pMax);
    }

    /**
     * Measurement update. Returns the innovation (z − estimate before update),
     * or {@link Double#NaN} if rejected by the gate.
     */
    public double update(double measurement, double measurementNoise, double gateAbs) {
        double innovation = measurement - estimate;
        if (Math.abs(innovation) > gateAbs) {
            return Double.NaN;
        }
        double r = Math.max(1e-6, measurementNoise);
        double k = p / (p + r);
        estimate += k * innovation;
        p = (1.0 - k) * p;
        return innovation;
    }

    public double getEstimate() {
        return estimate;
    }

    public double getVariance() {
        return p;
    }

    public double getSigma() {
        return Math.sqrt(Math.max(0.0, p));
    }
}
