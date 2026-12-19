package org.firstinspires.ftc.teamcode.Localization;

// Notices when the robot is pushed against a field wall and works out where that wall really is.
// No drive encoders (their speeds log 0), so contact = power toward the wall but the pods show it not moving that way.
// Each contact splits the miss between the pose and the wall by how sure each is: the pose part goes to the Kalman
// filter, the wall part is learned per wall (walls flex and fields aren't built exactly to size).
// Walls: 0 = -x, 1 = +x, 2 = -y, 3 = +y
public final class WallContact {
    // ---------------- Tuning ----------------
    // Contact: at least this field power toward the wall, at most this speed toward it (in/s) and turn rate (deg/s),
    // for this many seconds, with the pose within CONTACT_MAX_GAP in of the wall (farther = something else, a robot)
    public static double CONTACT_MIN_POWER = 0.1;
    public static double CONTACT_MAX_SPEED = 1.5;
    public static double CONTACT_MAX_TURN_DPS = 30;
    public static double CONTACT_TIME = 0.15;
    public static double CONTACT_MAX_GAP = 4;
    // While still pushed against it, measures again this often
    public static double REPEAT_SECONDS = 1.0;
    // How sure a wall's place is before any contact (field build), how much contacts spread (wall gives, bumps),
    // the most a wall can be learned away from the field drawing, and the least uncertainty it keeps (inches)
    public static double WALL_SIGMA = 1.0;
    public static double FLEX_SIGMA = 0.4;
    public static double SHIFT_MAX = 2.5;
    public static double MIN_WALL_SIGMA = 0.15;
    // ----------------------------------------

    // Learned outward shift of each wall from the field drawing (+ = farther out), and its variance. Static so it
    // carries over between op modes until the app restarts
    private static final double[] shift = new double[4];
    private static final double[] shiftVariance = {-1, -1, -1, -1};

    private final double[] pressedSince = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private final double[] lastMeasured = {Double.NEGATIVE_INFINITY, Double.NEGATIVE_INFINITY,
            Double.NEGATIVE_INFINITY, Double.NEGATIVE_INFINITY};
    private final boolean[] touching = new boolean[4];

    // Outward shift of a wall, inches: add it to a gap worked out from the field drawing
    public static double getShift(int wall) {
        return shift[wall];
    }

    public static double getShiftSigma(int wall) {
        return Math.sqrt(variance(wall));
    }

    // Forgets what was learned (new field)
    public static void resetLearned() {
        for (int i = 0; i < 4; i++) {
            shift[i] = 0;
            shiftVariance[i] = -1;
        }
    }

    private static double variance(int wall) {
        if (shiftVariance[wall] < 0) {
            shiftVariance[wall] = WALL_SIGMA * WALL_SIGMA;
        }
        return shiftVariance[wall];
    }

    /**
     * Call every loop for each wall. True when this loop counts as a (new or repeated) contact to measure.
     *
     * @param powerToward field power toward the wall sent this loop
     * @param speedToward measured speed toward the wall, in/s
     * @param turnRate measured turn rate, rad/s
     * @param gap gap from the pose to the wall, learned shift included, inches
     */
    public boolean update(int wall, double powerToward, double speedToward, double turnRate, double gap, double now) {
        boolean pressed = powerToward >= CONTACT_MIN_POWER && speedToward <= CONTACT_MAX_SPEED
                && Math.abs(Math.toDegrees(turnRate)) <= CONTACT_MAX_TURN_DPS && Math.abs(gap) <= CONTACT_MAX_GAP;
        if (!pressed) {
            pressedSince[wall] = Double.NaN;
            touching[wall] = false;
            return false;
        }
        if (Double.isNaN(pressedSince[wall])) {
            pressedSince[wall] = now;
        }
        if (now - pressedSince[wall] < CONTACT_TIME) {
            return false;
        }
        boolean first = !touching[wall];
        touching[wall] = true;
        if (first || now - lastMeasured[wall] >= REPEAT_SECONDS) {
            lastMeasured[wall] = now;
            return true;
        }
        return false;
    }

    // Pushed against this wall right now (past CONTACT_TIME)
    public boolean isTouching(int wall) {
        return touching[wall];
    }

    public void clear(int wall) {
        pressedSince[wall] = Double.NaN;
        touching[wall] = false;
    }

    /**
     * One contact with a gap of gap inches (shift included) while the pose's variance along that axis is
     * poseVariance. Learns the wall's share of the miss and returns the variance to give the pose measurement
     * (the robot is really gap inches farther out than the pose says, give or take that).
     */
    public static double learn(int wall, double gap, double poseVariance) {
        double wallVar = variance(wall);
        double measurementVariance = wallVar + FLEX_SIGMA * FLEX_SIGMA;
        double s = Math.max(1e-6, poseVariance) + measurementVariance;
        // Touching means the real gap is 0: the wall is that much closer than thought (its share of it)
        shift[wall] = Math.max(-SHIFT_MAX, Math.min(SHIFT_MAX, shift[wall] - wallVar / s * gap));
        shiftVariance[wall] = Math.max(MIN_WALL_SIGMA * MIN_WALL_SIGMA, wallVar * (1 - wallVar / s));
        return measurementVariance;
    }
}
