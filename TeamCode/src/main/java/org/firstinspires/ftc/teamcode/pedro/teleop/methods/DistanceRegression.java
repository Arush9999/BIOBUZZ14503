package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

/**
 * Least-squares shooter velocity vs distance, inches → ticks/s.
 *
 * Linear:    vel = a * d + b
 * Quadratic: vel = a * d^2 + b * d + c
 */
public final class DistanceRegression {

    private DistanceRegression() {}

    public static final class Fit {
        public final boolean valid;
        public final int degree;
        public final double a;
        public final double b;
        public final double c;
        public final double rSquared;
        public final String status;

        Fit(boolean valid, int degree, double a, double b, double c,
                double rSquared, String status) {
            this.valid = valid;
            this.degree = degree;
            this.a = a;
            this.b = b;
            this.c = c;
            this.rSquared = rSquared;
            this.status = status;
        }

        public double predict(double distanceIn) {
            if (!valid) {
                return Double.NaN;
            }
            if (degree == 1) {
                return a * distanceIn + b;
            }
            return (a * distanceIn + b) * distanceIn + c;
        }

        public String equation() {
            if (!valid) {
                return status;
            }
            if (degree == 1) {
                return String.format("vel = %.4f * d + %.1f", a, b);
            }
            return String.format("vel = %.6f * d^2 + %.4f * d + %.1f", a, b, c);
        }
    }

    public static Fit linear(double[] dist, double[] vel, int n) {
        if (n < 2) {
            return invalid(1, n, "Need 2+ samples");
        }
        double sumX = 0, sumY = 0, sumXX = 0, sumXY = 0;
        for (int i = 0; i < n; i++) {
            sumX += dist[i];
            sumY += vel[i];
            sumXX += dist[i] * dist[i];
            sumXY += dist[i] * vel[i];
        }
        double denom = n * sumXX - sumX * sumX;
        if (Math.abs(denom) < 1e-9) {
            return invalid(1, n, "Distances too similar");
        }
        double a = (n * sumXY - sumX * sumY) / denom;
        double b = (sumY - a * sumX) / n;
        return new Fit(true, 1, a, b, 0.0, rSquaredLinear(dist, vel, n, a, b), "OK");
    }

    public static Fit quadratic(double[] dist, double[] vel, int n) {
        if (n < 3) {
            return invalid(2, n, "Need 3+ samples");
        }
        // Normal equations for y = a x^2 + b x + c
        double s0 = n;
        double s1 = 0, s2 = 0, s3 = 0, s4 = 0;
        double t0 = 0, t1 = 0, t2 = 0;
        for (int i = 0; i < n; i++) {
            double x = dist[i];
            double y = vel[i];
            double x2 = x * x;
            s1 += x;
            s2 += x2;
            s3 += x2 * x;
            s4 += x2 * x2;
            t0 += y;
            t1 += x * y;
            t2 += x2 * y;
        }
        double[][] m = {
                {s4, s3, s2, t2},
                {s3, s2, s1, t1},
                {s2, s1, s0, t0}
        };
        if (!solve3(m)) {
            return invalid(2, n, "Singular fit");
        }
        double a = m[0][3];
        double b = m[1][3];
        double c = m[2][3];
        return new Fit(true, 2, a, b, c, rSquaredQuad(dist, vel, n, a, b, c), "OK");
    }

    private static Fit invalid(int degree, int n, String status) {
        return new Fit(false, degree, 0, 0, 0, Double.NaN, status);
    }

    private static double rSquaredLinear(double[] dist, double[] vel, int n, double a, double b) {
        return rSquared(dist, vel, n, d -> a * d + b);
    }

    private static double rSquaredQuad(double[] dist, double[] vel, int n, double a, double b, double c) {
        return rSquared(dist, vel, n, d -> (a * d + b) * d + c);
    }

    private interface Predict {
        double at(double d);
    }

    private static double rSquared(double[] dist, double[] vel, int n, Predict predict) {
        double mean = 0;
        for (int i = 0; i < n; i++) {
            mean += vel[i];
        }
        mean /= n;
        double ssTot = 0;
        double ssRes = 0;
        for (int i = 0; i < n; i++) {
            double err = vel[i] - predict.at(dist[i]);
            ssRes += err * err;
            double d = vel[i] - mean;
            ssTot += d * d;
        }
        if (ssTot < 1e-9) {
            return 1.0;
        }
        return 1.0 - ssRes / ssTot;
    }

    /** Gaussian elimination with partial pivoting. Augmented 3x4 in {@code m}. */
    private static boolean solve3(double[][] m) {
        for (int col = 0; col < 3; col++) {
            int pivot = col;
            for (int row = col + 1; row < 3; row++) {
                if (Math.abs(m[row][col]) > Math.abs(m[pivot][col])) {
                    pivot = row;
                }
            }
            if (Math.abs(m[pivot][col]) < 1e-12) {
                return false;
            }
            double[] tmp = m[col];
            m[col] = m[pivot];
            m[pivot] = tmp;
            double div = m[col][col];
            for (int j = col; j < 4; j++) {
                m[col][j] /= div;
            }
            for (int row = 0; row < 3; row++) {
                if (row == col) {
                    continue;
                }
                double factor = m[row][col];
                for (int j = col; j < 4; j++) {
                    m[row][j] -= factor * m[col][j];
                }
            }
        }
        return true;
    }
}
