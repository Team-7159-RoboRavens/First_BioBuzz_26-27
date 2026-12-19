package org.firstinspires.ftc.teamcode.Shooter;

import java.util.Random;

// Moves the clearance model's aim (center heading, middle of the RPM window) to the RPM and heading where the most balls
// go in, given how much each ball scatters. Worked out on the PC (ModelRpmTableGenerator, many simulated balls per
// spot) into HitChanceAimData; the robot only looks the shift up. Used with the SweepShotConfig settings only, and only
// when HitChanceAimData was made for the settings in use (same fingerprint as the model RPM table).
// 2026-12-14: with the video scatter, the center aim had 30-45% hit chance at 55-80 in and 40-58 deg off the CELL's
// center line (the far corners); 2-5 deg of heading and 3-5 RPM moved there gave 45-65%. Straight on, little change
public final class HitChanceAim {
    // ---------------- Scatter the table is made for (2026-12-14 sweep video, field logs) ----------------
    // Launch angle sd, deg (video ball-to-ball 2.4, part of it tracking error)
    public static double SD_LAUNCH_DEG = 2.0;
    // Ball speed sd, fraction (video 1.4%)
    public static double SD_SPEED = 0.014;
    // Heading sd when a ball leaves, deg (aim error at the feed, 12-14 logs)
    public static double SD_YAW_DEG = 1.0;
    // Flywheel RPM sd when a ball leaves (12-14 logs, counted balls vs target)
    public static double SD_RPM = 2.0;

    // ---------------- Table search ----------------
    // Simulated balls per tried aim, and the aims tried around the model's: RPM and heading steps either way
    public static int SAMPLES = 400;
    public static double RPM_RANGE = 12, RPM_STEP = 2;
    public static double YAW_RANGE_DEG = 7, YAW_STEP_DEG = 1;
    // Every aim within this hit chance of the best counts, the table takes their middle (a steadier answer than the
    // single best, which jumps around with the simulated scatter)
    public static double PLATEAU = 0.03;
    // The shifted aim must still have this much gap to the rim with no scatter, inches; also checked on the robot,
    // where only as much of the shift is used as keeps it (moving can bring it closer)
    public static double MIN_GAP = 0.5;
    // On the robot, when the whole shift leaves less than MIN_GAP: halving steps to find how much of it still does
    // (one simulated ball each, only then). 0 = the old all or nothing
    public static int PARTIAL_STEPS = 4;
    // Shooter distances to the middle of the rim (inches) and degrees off straight in front of the CELL it is made at
    public static final double[] DISTANCES = {24, 30, 36, 42, 48, 54, 60, 66, 72, 80, 90, 100};
    public static final double[] ANGLES = {0, 10, 20, 30, 40, 50, 60, 70};

    // On while SweepShotConfig's settings are in use and HitChanceAimData matches them (SweepShotConfig.apply)
    private static volatile boolean enabled = false;
    // Off while the model RPM table is built: that table is the model's own aim
    static volatile boolean paused = false;

    private HitChanceAim() {
    }

    // Turns the shift on if wanted and the saved table was made for the settings in use now. Returns if it is on
    public static boolean enable(boolean want) {
        enabled = want && HitChanceAimData.FINGERPRINT.equals(ShotCalculator.fingerprint())
                && HitChanceAimData.TABLE.length == ANGLES.length;
        return enabled;
    }

    public static boolean isOn() {
        return enabled && !paused;
    }

    // {RPM to add, heading to add in deg} at this distance and angle off (deg, 0-90), for a shooter on the +u side of
    // the CELL's center line (the other side flips the heading). Between table points, straight lines; ends held
    static void lookup(double distance, double offAngleDeg, double[] out) {
        double[][][] t = HitChanceAimData.TABLE;
        int a = segment(ANGLES, offAngleDeg);
        int d = segment(DISTANCES, distance);
        double fa = fraction(ANGLES, a, offAngleDeg);
        double fd = fraction(DISTANCES, d, distance);
        for (int k = 0; k < 2; k++) {
            double v00 = value(t[a][d][k]), v01 = value(t[a][d + 1][k]);
            double v10 = value(t[a + 1][d][k]), v11 = value(t[a + 1][d + 1][k]);
            out[k] = (v00 * (1 - fd) + v01 * fd) * (1 - fa) + (v10 * (1 - fd) + v11 * fd) * fa;
        }
    }

    private static double value(double v) {
        return Double.isNaN(v) ? 0 : v;
    }

    private static int segment(double[] grid, double x) {
        int i = 0;
        while (i < grid.length - 2 && x > grid[i + 1]) {
            i++;
        }
        return i;
    }

    private static double fraction(double[] grid, int i, double x) {
        double f = (x - grid[i]) / (grid[i + 1] - grid[i]);
        return Math.max(0, Math.min(1, f));
    }

    // ---------------- PC only: making the table ----------------
    // [angle][distance] = {RPM shift, heading shift deg, hit chance before, hit chance after}. Blue, robot on the high
    // side, so the field frame is the model's mirrored frame. Minutes of simulation, never on the robot
    static double[][][] build() {
        double[][] z = new double[SAMPLES][4];
        Random rnd = new Random(20261214);
        for (double[] row : z) {
            for (int k = 0; k < 4; k++) {
                row[k] = rnd.nextGaussian();
            }
        }
        double[][][] table = new double[ANGLES.length][DISTANCES.length][];
        double rimY = ShotClearanceModel.rimMiddleY();
        paused = true;
        try {
            for (int a = 0; a < ANGLES.length; a++) {
                for (int d = 0; d < DISTANCES.length; d++) {
                    double ang = Math.toRadians(ANGLES[a]);
                    double px = ShotClearanceModel.HIVE_X + DISTANCES[d] * Math.sin(ang);
                    double py = rimY + DISTANCES[d] * Math.cos(ang);
                    table[a][d] = spot(px + 72, py + 72, z, ANGLES[a] == 0);
                }
            }
        } finally {
            paused = false;
        }
        return table;
    }

    private static double[] spot(double x, double y, double[][] z, boolean straight) {
        double cellX = 72 + ShotClearanceModel.HIVE_X, cellY = 72 + ShotClearanceModel.rimMiddleY();
        double yawGuess = Math.atan2(cellY - y, cellX - x);
        double dist = Math.hypot(cellX - x, cellY - y);
        double guess = ShotCalculator.tableRPM(dist);
        ShotClearanceModel.forget();
        ShotClearanceModel.Result base = ShotClearanceModel.solve(x, y, 0, 0, guess, yawGuess, false);
        ShotClearanceModel.forget();
        if (!base.valid) {
            return new double[]{Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        }
        double sdAng = SD_LAUNCH_DEG, sdSpd = SD_SPEED, sdYaw = Math.toRadians(SD_YAW_DEG), sdRpm = SD_RPM;
        double before = ShotClearanceModel.hitChance(x, y, base.rpm, base.yaw, z, sdAng, sdSpd, sdYaw, sdRpm);
        int nr = (int) Math.round(2 * RPM_RANGE / RPM_STEP) + 1;
        int nw = straight ? 1 : (int) Math.round(2 * YAW_RANGE_DEG / YAW_STEP_DEG) + 1;
        double[][] p = new double[nr][nw];
        double best = -1;
        for (int i = 0; i < nr; i++) {
            for (int j = 0; j < nw; j++) {
                double r = base.rpm - RPM_RANGE + i * RPM_STEP;
                double w = base.yaw + (straight ? 0 : Math.toRadians(-YAW_RANGE_DEG + j * YAW_STEP_DEG));
                if (ShotClearanceModel.check(x, y, 0, 0, r, w, false) < MIN_GAP) {
                    p[i][j] = -1;
                    continue;
                }
                p[i][j] = ShotClearanceModel.hitChance(x, y, r, w, z, sdAng, sdSpd, sdYaw, sdRpm);
                best = Math.max(best, p[i][j]);
            }
        }
        if (best < 0) {
            return new double[]{0, 0, before, before};
        }
        // Middle of the aims within PLATEAU of the best, weighted by how far above that line
        double floor = best - PLATEAU, sw = 0, sr = 0, sy = 0;
        for (int i = 0; i < nr; i++) {
            for (int j = 0; j < nw; j++) {
                double wt = p[i][j] - floor;
                if (wt > 0) {
                    sw += wt;
                    sr += wt * (-RPM_RANGE + i * RPM_STEP);
                    sy += wt * (straight ? 0 : -YAW_RANGE_DEG + j * YAW_STEP_DEG);
                }
            }
        }
        double dr = sr / sw, dy = sy / sw;
        double w = base.yaw + Math.toRadians(dy);
        if (ShotClearanceModel.check(x, y, 0, 0, base.rpm + dr, w, false) < MIN_GAP) {
            // The middle of the best aims misses with no scatter (a curved plateau): the single best instead
            for (int i = 0; i < nr; i++) {
                for (int j = 0; j < nw; j++) {
                    if (p[i][j] == best) {
                        dr = -RPM_RANGE + i * RPM_STEP;
                        dy = straight ? 0 : -YAW_RANGE_DEG + j * YAW_STEP_DEG;
                    }
                }
            }
        }
        double after = ShotClearanceModel.hitChance(x, y, base.rpm + dr, base.yaw + Math.toRadians(dy), z,
                sdAng, sdSpd, sdYaw, sdRpm);
        if (after <= before) {
            // Too close to call (very short shots, where the model's own aim sits under MIN_GAP): no shift
            return new double[]{0, 0, before, before};
        }
        return new double[]{dr, dy, before, after};
    }
}
