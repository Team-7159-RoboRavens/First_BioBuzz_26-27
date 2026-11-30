package org.firstinspires.ftc.teamcode.Localization;

/**
 * Notices when the drive wheels and the odometry pods disagree about how the robot is moving, which happens when the
 * robot is hit, pushed, lifted or a pod skips. It learns on its own how the four wheel speeds map to the pods' forward
 * and left speed (so motor directions, wheel size and mecanum strafe loss don't need to be set), then compares the two
 * every loop. A disagreement doesn't say which one is wrong (when pushed the pods are usually right and the wheels slip),
 * so it is only used to trust the Limelight more for a moment.
 */
public final class SlipDetector {
    // ---------------- Tuning ----------------
    // Counts as slipping when the pods and the wheels differ by more than this, in/s
    public static double SLIP_SPEED = 12;
    // How long the wheel to pod fit remembers, seconds
    public static double FIT_MEMORY_SECONDS = 30;
    // Seconds of driving faster than FIT_MIN_SPEED before the fit is trusted
    public static double FIT_WARMUP_SECONDS = 2;
    public static double FIT_MIN_SPEED = 8;
    // ----------------------------------------

    private static final int WHEELS = 4;
    // Sums for the least squares fit, with old samples fading out: S = sum w w^T, T = sum w [forward, left]
    private final double[] s = new double[WHEELS * WHEELS];
    private final double[] tForward = new double[WHEELS];
    private final double[] tLeft = new double[WHEELS];
    private final double[] fitForward = new double[WHEELS];
    private final double[] fitLeft = new double[WHEELS];
    private final double[] inverse = new double[WHEELS * WHEELS];
    private final double[] work = new double[WHEELS * WHEELS];
    private double warmupSeconds = 0;
    private boolean haveFit = false;
    private double lastDifference = 0;
    private boolean slipping = false;

    /**
     * @param wheelVelocities the four drive wheel encoder speeds (any units, same order every call)
     * @param podForward pod speed forward in the robot frame, in/s
     * @param podLeft pod speed to the left in the robot frame, in/s
     * @param dt seconds since the last call
     * @return true if the wheels and pods disagree this loop
     */
    public boolean update(double[] wheelVelocities, double podForward, double podLeft, double dt) {
        if (haveFit) {
            double predictedForward = 0;
            double predictedLeft = 0;
            for (int i = 0; i < WHEELS; i++) {
                predictedForward += fitForward[i] * wheelVelocities[i];
                predictedLeft += fitLeft[i] * wheelVelocities[i];
            }
            lastDifference = Math.hypot(podForward - predictedForward, podLeft - predictedLeft);
            slipping = warmupSeconds >= FIT_WARMUP_SECONDS && lastDifference > SLIP_SPEED;
        }
        // Learn only from normal driving, so a hit doesn't teach the fit
        if (!slipping && dt > 0) {
            double keep = Math.exp(-dt / FIT_MEMORY_SECONDS);
            for (int i = 0; i < WHEELS * WHEELS; i++) {
                s[i] *= keep;
            }
            for (int i = 0; i < WHEELS; i++) {
                tForward[i] *= keep;
                tLeft[i] *= keep;
            }
            for (int i = 0; i < WHEELS; i++) {
                for (int j = 0; j < WHEELS; j++) {
                    s[i * WHEELS + j] += wheelVelocities[i] * wheelVelocities[j] * dt;
                }
                tForward[i] += wheelVelocities[i] * podForward * dt;
                tLeft[i] += wheelVelocities[i] * podLeft * dt;
            }
            if (Math.hypot(podForward, podLeft) > FIT_MIN_SPEED) {
                warmupSeconds += dt;
            }
            solveFit();
        }
        return slipping;
    }

    public boolean isSlipping() { return slipping; }

    // How far apart the pods and wheels were on the last update, in/s
    public double getDifference() { return lastDifference; }

    // fit = (S + small ridge)^-1 T, the ridge keeps it solvable before the robot has driven every direction
    private void solveFit() {
        double trace = 0;
        for (int i = 0; i < WHEELS; i++) {
            trace += s[i * WHEELS + i];
        }
        if (trace <= 0) {
            return;
        }
        System.arraycopy(s, 0, work, 0, WHEELS * WHEELS);
        for (int i = 0; i < WHEELS; i++) {
            work[i * WHEELS + i] += 1e-4 * trace;
        }
        if (!invert4x4(work, inverse)) {
            return;
        }
        for (int i = 0; i < WHEELS; i++) {
            double f = 0;
            double l = 0;
            for (int j = 0; j < WHEELS; j++) {
                f += inverse[i * WHEELS + j] * tForward[j];
                l += inverse[i * WHEELS + j] * tLeft[j];
            }
            fitForward[i] = f;
            fitLeft[i] = l;
        }
        haveFit = true;
    }

    // Gauss-Jordan with partial pivoting, a is overwritten
    private static boolean invert4x4(double[] a, double[] out) {
        int n = WHEELS;
        for (int i = 0; i < n * n; i++) {
            out[i] = i % (n + 1) == 0 ? 1 : 0;
        }
        for (int col = 0; col < n; col++) {
            int pivot = col;
            for (int r = col + 1; r < n; r++) {
                if (Math.abs(a[r * n + col]) > Math.abs(a[pivot * n + col])) {
                    pivot = r;
                }
            }
            if (Math.abs(a[pivot * n + col]) < 1e-12) {
                return false;
            }
            if (pivot != col) {
                for (int k = 0; k < n; k++) {
                    double t = a[col * n + k]; a[col * n + k] = a[pivot * n + k]; a[pivot * n + k] = t;
                    t = out[col * n + k]; out[col * n + k] = out[pivot * n + k]; out[pivot * n + k] = t;
                }
            }
            double d = a[col * n + col];
            for (int k = 0; k < n; k++) {
                a[col * n + k] /= d;
                out[col * n + k] /= d;
            }
            for (int r = 0; r < n; r++) {
                if (r == col) {
                    continue;
                }
                double f = a[r * n + col];
                if (f == 0) {
                    continue;
                }
                for (int k = 0; k < n; k++) {
                    a[r * n + k] -= f * a[col * n + k];
                    out[r * n + k] -= f * out[col * n + k];
                }
            }
        }
        return true;
    }
}
