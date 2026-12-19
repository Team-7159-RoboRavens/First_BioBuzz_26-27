package org.firstinspires.ftc.teamcode.Shooter;

// Flies the ball (gravity, drag, backspin lift) into the CELL opening and picks the RPM and shooter heading that keep the
// ball farthest from every edge of the opening: the bottom lip, the sides and the peaked top. Works while moving, the
// robot's speed is added to the ball. Opening shape from the official field CAD, for the raised CELL on the robot's side.
// Works in a frame where our HIVE is at +x and the robot is on the +y side, other cases are mirrored into it.
public class ShotClearanceModel {
    // ---------------- Tuning: ball flight (fitted to the RPM table 2026-11-28, refit 2026-11-30) ----------------
    // Ball speed leaving the shooter for each RPM, in/s, and its angle up from flat
    // Refit from 17 standing teleop shots at 37-65 in (2026-11-30): at 1.15 / DRAG 0.00122 the model aimed every shot
    // 7 in above the lip, but they went in at the top center (37-50 in) or hit the top bar (54-65 in). Fitting speed
    // and drag to that put the logged shots within 0.6 in rms of what was watched, and cut the model's RPM 5-11.
    // 2026-12-04 teleop: 11 tagged standing shots at 38 and 49 in all hit the bottom bar or just over / under it.
    // Alone they fit 1.118, but that gives the old settings' RPM, which went 11 in over the lip on 2026-11-30. Between
    // the two days (lip ~181 / top ~190 RPM at 38 in, ~192 / ~200 at 49 in): 1.14 aims 186 / 195, about +3 RPM.
    // 2026-12-04 second run at 1.14: shots at 185-191 RPM, 38-44 in, went in or just over the lip (4 tagged "a little
    // short", 5 "in" at the same RPM), still a little low. 1.13: +1.6 RPM at 38-42 in, +1.8 at 49 in.
    // 1.115 (2026-12-04 late): 37 tagged 2026-12-04 teleop shots replayed at their logged pose and RPM. At 1.13 the
    // model called 2 of 3 short misses in and put "short but in" balls 2-3 in over the lip; at 1.11-1.115 those sit
    // 0-1 in over it and the "in" balls stay in. Also gives 191.8 RPM at auto volley 1 (191-192 scored) and 190.8 at
    // shoot pose 2 (191 / 192 went in), where 1.13 gave 189.2 / 188.3
    // 1.135 (2026-12-06): later aim changes put 1.115 at 194.3 RPM at auto volley 1, which scores at 191, and the
    // tripod video had 78 in shots go long by ~4 RPM. 1.135 (drag kept) fits both within 0.3 RPM with no RPM_TRIM.
    // 1.150 with the lip raised 3.5 in (OPENING_V): the middle of what goes in stays 191.1 at volley 1, 233.1 at 78 in
    public static double BALL_SPEED_PER_RPM = 1.150;
    public static double LAUNCH_ANGLE_DEG = 72;
    // Air drag, 1/in: 0.00122 is a 2.8 in, 0.055 lb ball with a drag coefficient of 0.5. The refit gave 0.00037: far
    // shots carried further than that drag allows
    public static double DRAG = 0.00037;
    // Backspin lift, 1/in, pushes up across the ball's path. 0 turns it off
    public static double LIFT = 0.0008;
    // Height the ball leaves the shooter, inches off the floor (ball center at the hood's end, robot CAD)
    public static double SHOOTER_HEIGHT = 171.4 / 25.4;
    public static double BALL_RADIUS = 1.4;

    // ---------------- Opening shape (field CAD, inches) ----------------
    // The CELL leans back this many degrees: its opening faces the robot's side and up by this much
    public static double CELL_TILT_DEG = 30;
    // Inner edge of the opening rim, across (u, from the HIVE's middle) and up the opening face (v):
    // flat bottom, straight sides and a peaked top. v = -y sin(tilt) + z cos(tilt), field center origin
    public static double[] OPENING_U = {-10, -10, 10, 10, 0};
    // Bottom is the CAD lip (36.67) + 3.5: the 12-04 lip-touch tags had 2.4 in of room at the CAD lip and the driver saw
    // the low end of the "goes in" RPM range too low (2026-12-06). Fit with BALL_SPEED_PER_RPM 1.150: 9 of 36 tags wrong
    public static double[] OPENING_V = {44.44, 40.17, 40.17, 44.44, 50.84};
    // Depth along the CELL (a = y cos(tilt) + z sin(tilt)): front of the rim, back of the rim, back wall
    public static double RIM_FRONT = 43.43;
    public static double RIM_BACK = 41.43;
    public static double CELL_BACK = 31.41;
    // HIVE middle from the field center along x (blue +x)
    public static double HIVE_X = 12.76;

    // ---------------- Tuning: search ----------------
    // RPM and heading searched around the table RPM and the plain aim, the first loop or after a bad result.
    // Wide so fast moving shots can use whatever RPM the physics needs
    public static double RPM_SEARCH = 40;
    public static double YAW_SEARCH_DEG = 9;
    // Grid spacing of that first search, then RPM and heading are solved together from its best point
    public static double RPM_GRID = 8;
    public static double YAW_GRID_DEG = 3;
    // Solved this closely, RPM and degrees. Were 0.15 / 0.06, much finer than the flywheel (+-3 RPM) or the turn can
    // hold. Replay of 2101 logged loops (2026-11-30): simulated shots per loop 35 -> 25, answers moved 0.26 RPM and
    // 0.12 deg on average, average gap to the rim 2.19 -> 2.17 in
    public static double RPM_TOLERANCE = 0.5;
    public static double YAW_TOLERANCE_DEG = 0.2;
    // Most simulated shots per loop when starting from the last answer, and when starting over
    public static int MAX_WARM_SHOTS = 40;
    public static int MAX_COLD_SHOTS = 70;
    // Simulation step, seconds. The closest pass to each edge is found between steps, so this can stay coarse
    public static double SIM_DT = 0.012;
    // The search keeps the ball away from every edge, not only the closest one: gaps much bigger than this many inches
    // count less. Smaller = only the closest edge matters
    public static double EDGE_SOFTNESS = 0.75;
    // The search wants this many inches more room above the bottom lip than from the other edges. A ball that clips the
    // top edge usually still goes in, one that clips the lip falls short, so this leans shots a little harder. 0 = same
    public static double LIP_MARGIN = 0.1;
    // Sideways aim. The top or lip is almost always the closest edge, so the sides hardly changed the score and the
    // ball crossed the rim up to 4 in off center on angled shots, leaving ~3 in to the far side (2026-12-04: angled
    // shots far side). Now the search aims the ball through the middle of the rim (where the peaked top is highest),
    // unless that leaves less than MIN_SIDE_GAP to a side edge, then it moves away from that side until it has it.
    // Penalty per inch the ball crosses off center (0 = the old search)
    public static double CENTER_WEIGHT = 0.3;
    // Smallest gap wanted to each side edge of the rim, inches, and the penalty per inch short of it. Must be more
    // than CENTER_WEIGHT so it wins over centering
    public static double MIN_SIDE_GAP = 5;
    public static double SIDE_WEIGHT = 2;
    // A shot that goes in has its score times exp(-penalty / this), so it always beats a miss
    public static double PENALTY_SCALE = 3;
    // True = aim first: the heading comes straight from the geometry, no simulated shots (the ball's flat path through
    // the HIVE's center halfway through the rim, where the peaked top is highest, see centerYaw), then the RPM halfway
    // between the lowest and highest RPM that go in at that heading. Most misses are high / low (ball speed, flywheel),
    // so the RPM is centered in what goes in rather than set for the biggest gap. The two-way RPM and heading search is
    // only used when no RPM goes in at that heading (close range). False = always the two-way search
    public static boolean HEADING_FIRST = true;
    // Where in that RPM window to shoot, 0 = lowest RPM that goes in, 1 = highest (the window is 12-16 RPM wide at
    // 44-76 in). Was 0.6 for far shots landing low; that is fixed in BALL_SPEED_PER_RPM now, so back to the middle.
    // Raise it if shots still land short more often than long
    public static double RPM_WINDOW_POINT = 0.5;
    // Steep angles: past STEEP_ANGLE_DEG off straight in front of the CELL the heading is searched for the most room
    // between the simulated ball and the closer of its two sides (left side + left roof edge vs right side + right roof
    // edge, closest pass over its whole way through the rim) at the center aim's RPM, then the RPM window is found again
    // at that heading. 2026-12-11 (driver): at steep angles the center aim went a little too close to the near edge. The
    // center aim puts the ball's flat path through u = 0 halfway through the rim, but the ball is still coming down
    // there, so it is higher at the front of the rim where the peaked roof makes the opening narrower: offline at 55 in
    // the near side had 0.5-1.6 in and the far side 3.3-3.6 in.
    // Search: 1 deg each way picks the direction, then STEEP_MAX_STEPS golden section steps up to STEEP_SEARCH_DEG that
    // way (about 12 + the RPM window's ~4 extra simulated shots, steep shots only). Kept only if the closest edge of any
    // kind ends up no closer than with the center aim. Offline (standing): closest edge 55 in / 65 deg 0.82 -> 1.45 in,
    // 70 in / 70 deg 0.48 -> 1.33, 42 in / 60 deg 0.50 -> 1.11, never worse; the aim moves 1-5 in toward the far side
    // and the RPM up to ~3.5. Blended in over STEEP_BLEND_DEG past STEEP_ANGLE_DEG so the aim doesn't jump there.
    // STEEP_ROUNDS > 1 repeats it at the new RPM: offline that drifted past the balance and was worse, keep 1.
    // A huge STEEP_ANGLE_DEG = the plain center aim. Changes the RPM table: run tools/gen_model_table.ps1 after
    public static double STEEP_ANGLE_DEG = 40;
    public static double STEEP_BLEND_DEG = 5;
    public static double STEEP_SEARCH_DEG = 5;
    public static int STEEP_MAX_STEPS = 7;
    public static int STEEP_ROUNDS = 1;

    public static class Result {
        public boolean valid;
        public double rpm;
        // Field heading the ball should leave at, radians (Pedro frame)
        public double yaw;
        // Smallest gap between the ball and the opening's edge, inches (negative = misses by about that much)
        public double clearance;
        // Shots simulated for this answer
        public int shots;
    }

    // Closest the ball came to each edge of the opening on the last simulated shot, inches, and the last two samples
    private static double[] edgeGap = new double[8];
    private static double[] gapBack1 = new double[8];
    private static double[] gapBack2 = new double[8];

    // Kept between calls so each loop starts from the last answer, as an offset from the table RPM and plain aim
    private static boolean haveLast = false;
    private static double lastRpmOffset, lastYawOffset;
    private static boolean lastRed, lastSide;

    // Simulation inputs for this solve, in the mirrored frame
    private static double px, py, pz, rvx, rvy;
    private static double tiltSin, tiltCos, launchSin, launchCos;
    private static int shots;

    // Search triangle: 3 points of (RPM, heading in YAW_UNIT_DEG steps) and their scores
    private static final double[][] simplex = new double[3][2];
    private static final double[] simplexScore = new double[3];
    // One degree of heading moves the ball about as much as 1 / 0.7 RPM, so the search steps both alike
    private static final double YAW_UNIT_DEG = 0.7;

    // Next solve starts over instead of from the last answer (after solves somewhere else, like building a table)
    public static void forget() {
        haveLast = false;
    }

    // (x, y) = shooter when the ball leaves, Pedro inches. (vx, vy) = its field speed then, in/s, robot speed plus turning.
    // rpmGuess and yawGuess = table RPM and plain aim heading (radians) to search around
    public static Result solve(double x, double y, double vx, double vy,
                               double rpmGuess, double yawGuess, boolean red) {
        return solve(x, y, vx, vy, rpmGuess, yawGuess, red, RPM_SEARCH);
    }

    // rpmSearch = how far either side of rpmGuess the first grid looks, RPM. Smaller when rpmGuess is already the
    // model's own RPM (from ShotCalculator's model table), so starting over takes fewer simulated shots
    public static Result solve(double x, double y, double vx, double vy,
                               double rpmGuess, double yawGuess, boolean red, double rpmSearch) {
        // Mirror so our HIVE is at +x and the robot is on +y
        double sx = red ? -1 : 1;
        boolean plusSide = y >= 72;
        double sy = plusSide ? 1 : -1;
        setFrame(x, y, vx, vy, red);
        double guessYaw = Math.atan2(Math.sin(yawGuess) * sy, Math.cos(yawGuess) * sx);
        shots = 0;
        // check() and other solves fly in other frames since: hard() must not reuse their last flight
        lastFlownRpm = Double.NaN;

        // Heading is searched in YAW_UNIT_DEG steps from the plain aim
        double yawUnit = Math.toRadians(YAW_UNIT_DEG);
        boolean warm = haveLast && lastRed == red && lastSide == plusSide;
        double startRpm = warm ? rpmGuess + lastRpmOffset : rpmGuess;
        if (HEADING_FIRST && centerAim(startRpm, warm ? 1 : rpmSearch)) {
            hitChanceShift();
            simplex[0][0] = hfRpm;
            simplex[0][1] = (hfYaw - guessYaw) / yawUnit;
        } else if (warm) {
            solveBoth(rpmGuess + lastRpmOffset, lastYawOffset / yawUnit, 1, guessYaw, yawUnit, shots + MAX_WARM_SHOTS);
        } else {
            // Coarse grid of RPM and heading, then both solved together from its best point
            double rpm = rpmGuess, yawSteps = 0, best = -1e9;
            double yawRange = YAW_SEARCH_DEG / YAW_UNIT_DEG, yawGrid = YAW_GRID_DEG / YAW_UNIT_DEG;
            for (double r = rpmGuess - rpmSearch; r <= rpmGuess + rpmSearch + 1e-9; r += RPM_GRID) {
                for (double w = -yawRange; w <= yawRange + 1e-9; w += yawGrid) {
                    double c = score(r, guessYaw + w * yawUnit);
                    if (c > best) { best = c; rpm = r; yawSteps = w; }
                }
            }
            solveBoth(rpm, yawSteps, RPM_GRID / 2, guessYaw, yawUnit, shots + MAX_COLD_SHOTS);
        }
        double rpm = simplex[0][0];
        double yawSteps = simplex[0][1];
        double yaw = guessYaw + yawSteps * yawUnit;
        Result result = new Result();
        result.clearance = clearance(rpm, yaw);
        result.valid = result.clearance > 0;
        result.rpm = rpm;
        result.shots = shots;
        // Back to the field frame
        result.yaw = Math.atan2(Math.sin(yaw) * sy, Math.cos(yaw) * sx);
        // Start over next time if it found no shot or wandered far from the guess
        haveLast = result.valid && Math.abs(rpm - rpmGuess) < 2 * RPM_SEARCH
                && Math.abs(yawSteps * YAW_UNIT_DEG) < 2 * YAW_SEARCH_DEG;
        lastRpmOffset = rpm - rpmGuess;
        lastYawOffset = yawSteps * yawUnit;
        lastRed = red;
        lastSide = plusSide;
        return result;
    }

    // One shot at exactly this RPM and field heading (radians, Pedro frame), no search: the gap to the closest edge,
    // inches (negative = misses by about that much). Same (x, y, vx, vy) as solve(). Doesn't change solve()'s last answer
    public static double check(double x, double y, double vx, double vy, double rpm, double yaw, boolean red) {
        double sx = red ? -1 : 1;
        double sy = y >= 72 ? 1 : -1;
        setFrame(x, y, vx, vy, red);
        return clearance(rpm, Math.atan2(Math.sin(yaw) * sy, Math.cos(yaw) * sx));
    }

    // Simulation inputs in the mirrored frame (our HIVE at +x, robot on +y)
    private static void setFrame(double x, double y, double vx, double vy, boolean red) {
        double sx = red ? -1 : 1;
        double sy = y >= 72 ? 1 : -1;
        px = (x - 72) * sx;
        py = (y - 72) * sy;
        pz = SHOOTER_HEIGHT;
        rvx = vx * sx;
        rvy = vy * sy;
        tiltSin = Math.sin(Math.toRadians(CELL_TILT_DEG));
        tiltCos = Math.cos(Math.toRadians(CELL_TILT_DEG));
        launchSin = Math.sin(Math.toRadians(LAUNCH_ANGLE_DEG));
        launchCos = Math.cos(Math.toRadians(LAUNCH_ANGLE_DEG));
    }

    // Nelder-Mead on RPM and heading together, from a triangle this many RPM (and heading steps) across.
    // The best point ends up in simplex[0]
    private static void solveBoth(double rpm, double yawSteps, double size, double guessYaw, double yawUnit,
                                  int maxShots) {
        double[][] p = simplex;
        double[] f = simplexScore;
        p[0][0] = rpm; p[0][1] = yawSteps;
        p[1][0] = rpm + size; p[1][1] = yawSteps;
        p[2][0] = rpm; p[2][1] = yawSteps + size;
        for (int i = 0; i < 3; i++) {
            f[i] = score(p[i][0], guessYaw + p[i][1] * yawUnit);
        }
        double tolR = RPM_TOLERANCE, tolW = YAW_TOLERANCE_DEG / YAW_UNIT_DEG;
        while (shots < maxShots) {
            sortSimplex();
            double spreadR = Math.max(Math.abs(p[1][0] - p[0][0]), Math.abs(p[2][0] - p[0][0]));
            double spreadW = Math.max(Math.abs(p[1][1] - p[0][1]), Math.abs(p[2][1] - p[0][1]));
            if (spreadR < tolR && spreadW < tolW) {
                break;
            }
            // Mirror the worst point through the middle of the other two
            double cr = (p[0][0] + p[1][0]) / 2, cw = (p[0][1] + p[1][1]) / 2;
            double rr = 2 * cr - p[2][0], rw = 2 * cw - p[2][1];
            double fr = score(rr, guessYaw + rw * yawUnit);
            if (fr > f[0]) {
                // Better than the best, try going twice as far
                double er = 3 * cr - 2 * p[2][0], ew = 3 * cw - 2 * p[2][1];
                double fe = score(er, guessYaw + ew * yawUnit);
                if (fe > fr) { set(2, er, ew, fe); } else { set(2, rr, rw, fr); }
            } else if (fr > f[1]) {
                set(2, rr, rw, fr);
            } else {
                // Pull in: halfway to the mirrored point if it beat the worst, otherwise halfway to the worst
                boolean outside = fr > f[2];
                double kr = outside ? (cr + rr) / 2 : (cr + p[2][0]) / 2;
                double kw = outside ? (cw + rw) / 2 : (cw + p[2][1]) / 2;
                double fk = score(kr, guessYaw + kw * yawUnit);
                if (fk > (outside ? fr : f[2])) {
                    set(2, kr, kw, fk);
                } else {
                    // Shrink toward the best point
                    for (int i = 1; i < 3; i++) {
                        p[i][0] = (p[i][0] + p[0][0]) / 2;
                        p[i][1] = (p[i][1] + p[0][1]) / 2;
                        f[i] = score(p[i][0], guessYaw + p[i][1] * yawUnit);
                    }
                }
            }
        }
        sortSimplex();
    }

    private static void set(int i, double r, double w, double score) {
        simplex[i][0] = r;
        simplex[i][1] = w;
        simplexScore[i] = score;
    }

    // Best first
    private static void sortSimplex() {
        for (int i = 0; i < 2; i++) {
            for (int j = 0; j < 2 - i; j++) {
                if (simplexScore[j + 1] > simplexScore[j]) {
                    double t = simplexScore[j]; simplexScore[j] = simplexScore[j + 1]; simplexScore[j + 1] = t;
                    double[] q = simplex[j]; simplex[j] = simplex[j + 1]; simplex[j + 1] = q;
                }
            }
        }
    }

    // Clearance for one shot in the mirrored frame, inches: > 0 went in with this gap to the rim, < 0 missed
    public static double clearance(double rpm, double yaw) {
        return fly(rpm, yaw, false);
    }

    // What the search maximizes: the gap to the closest edge, plus a little for the others
    private static double score(double rpm, double yaw) {
        shots++;
        lastFlownRpm = rpm;
        lastFlownYaw = yaw;
        return fly(rpm, yaw, true);
    }

    // Gravity, air drag and backspin lift for this ball velocity, into accel
    private static final double[] accel = new double[3];
    private static void acceleration(double vx, double vy, double vz) {
        double sp = Math.sqrt(vx * vx + vy * vy + vz * vz);
        double hs = Math.sqrt(vx * vx + vy * vy);
        double ax = -DRAG * sp * vx;
        double ay = -DRAG * sp * vy;
        double az = -DRAG * sp * vz - 386.09;
        if (LIFT != 0 && hs > 1e-6) {
            double k = LIFT * sp;
            ax -= k * vz * vx / hs;
            ay -= k * vz * vy / hs;
            az += k * hs;
        }
        accel[0] = ax;
        accel[1] = ay;
        accel[2] = az;
    }

    private static double fly(double rpm, double yaw, boolean soft) {
        double speed = BALL_SPEED_PER_RPM * rpm;
        double flat = speed * launchCos;
        double vx = flat * Math.cos(yaw) + rvx;
        double vy = flat * Math.sin(yaw) + rvy;
        double vz = speed * launchSin;
        double x = px, y = py, z = pz;
        double dt = SIM_DT;
        int edges = Math.min(OPENING_U.length, OPENING_V.length);
        if (edgeGap.length < edges) {
            edgeGap = new double[edges];
            gapBack1 = new double[edges];
            gapBack2 = new double[edges];
        }
        for (int i = 0; i < edges; i++) {
            edgeGap[i] = 1e9;
            gapBack1[i] = 1e9;
            gapBack2[i] = 1e9;
        }
        double near = 1e9;
        boolean entered = false;
        crossFrontU = Double.NaN;
        crossBackU = Double.NaN;
        double prevA = y * tiltCos + z * tiltSin;
        double prevU = x - HIVE_X, prevV = -y * tiltSin + z * tiltCos;
        for (double t = 0; t < 1.5; t += dt) {
            // Midpoint step: the speed halfway through the step sets both the move and the change in speed
            acceleration(vx, vy, vz);
            double mx = vx + accel[0] * dt / 2, my = vy + accel[1] * dt / 2, mz = vz + accel[2] * dt / 2;
            acceleration(mx, my, mz);
            x += mx * dt; y += my * dt; z += mz * dt;
            vx += accel[0] * dt; vy += accel[1] * dt; vz += accel[2] * dt;
            double u = x - HIVE_X;
            double v = -y * tiltSin + z * tiltCos;
            double a = y * tiltCos + z * tiltSin;
            if (entered && a < RIM_BACK) {
                // Past the back of the rim: the ball is in. The CELL's floor and walls past the rim don't count (they
                // were measured up to 2 in past it and taken as the lip and sides: on angled shots that cut the
                // room toward the far side, and far out it put the lip's closest pass inside the CELL). Last gaps at
                // the exact point it left the rim
                double f = (prevA - RIM_BACK) / (prevA - a);
                double bu = prevU + (u - prevU) * f, bv = prevV + (v - prevV) * f;
                for (int i = 0; i < edges; i++) {
                    edgeGap[i] = Math.min(edgeGap[i], segmentDistance(bu, bv, i) - BALL_RADIUS);
                }
                crossBackU = bu;
                return inScore(edges, soft);
            }
            // Gap to the rim (a short tube of the opening's shape from RIM_BACK to RIM_FRONT)
            double da = Math.max(0, Math.max(a - RIM_FRONT, RIM_BACK - a));
            for (int i = 0; i < edges && (da < 10 || gapBack1[i] < 1e8); i++) {
                double gap = 1e9;
                if (da < 10) {
                    double e = segmentDistance(u, v, i);
                    gap = Math.sqrt(e * e + da * da) - BALL_RADIUS;
                }
                if (gap < edgeGap[i]) {
                    edgeGap[i] = gap;
                }
                // The closest pass is usually between two steps: fit a parabola through the last three gaps
                double g1 = gapBack1[i], g2 = gapBack2[i];
                if (g1 < g2 && g1 <= gap && g2 < 1e8 && gap < 1e8) {
                    double curve = g2 - 2 * g1 + gap;
                    if (curve > 1e-9) {
                        double low = g1 - (g2 - gap) * (g2 - gap) / (8 * curve);
                        if (low < edgeGap[i]) {
                            edgeGap[i] = low;
                        }
                    }
                }
                gapBack2[i] = g1;
                gapBack1[i] = gap;
            }
            if (!entered) {
                if (prevA >= RIM_FRONT && a < RIM_FRONT) {
                    // Where it crossed the front of the rim
                    double f = (prevA - RIM_FRONT) / (prevA - a);
                    double cu = prevU + (u - prevU) * f, cv = prevV + (v - prevV) * f;
                    crossFrontU = cu;
                    if (!inside(cu, cv)) {
                        return lastHard = -edgeDistance(cu, cv) - BALL_RADIUS;
                    }
                    entered = true;
                } else if (a > CELL_BACK - BALL_RADIUS && a < RIM_FRONT
                        && (inside(u, v) || edgeDistance(u, v) < 0.5 + BALL_RADIUS)) {
                    // Ran into the CELL from behind or below the opening
                    return lastHard = -BALL_RADIUS - 1;
                }
                double out = inside(u, v) ? 0 : edgeDistance(u, v);
                double ahead = Math.max(0, a - RIM_FRONT);
                near = Math.min(near, Math.sqrt(out * out + ahead * ahead));
                if (vz < 0 && z < 30) {
                    return lastHard = -near - BALL_RADIUS;
                }
            }
            prevA = a;
            prevU = u;
            prevV = v;
        }
        if (!entered) {
            return lastHard = -near - BALL_RADIUS;
        }
        return inScore(edges, soft);
    }

    // Gap to the closest edge, or with soft (the search) a smooth minimum that also rewards room from the other edges
    // and counts the bottom lip LIP_MARGIN closer than it is
    private static double inScore(int edges, boolean soft) {
        double hardMin = 1e9;
        for (int i = 0; i < edges; i++) {
            hardMin = Math.min(hardMin, edgeGap[i]);
        }
        lastHard = hardMin;
        double min = 1e9;
        for (int i = 0; i < edges; i++) {
            min = Math.min(min, edgeGap(i, soft));
        }
        if (!soft) {
            return min;
        }
        double sum = 0;
        double side = 1e9;
        for (int i = 0; i < edges; i++) {
            sum += Math.exp(-(edgeGap(i, true) - min) / EDGE_SOFTNESS);
            if (isSideEdge(i)) {
                side = Math.min(side, edgeGap[i]);
            }
        }
        double score = min - EDGE_SOFTNESS * Math.log(sum);
        if (score <= 0) {
            return score;
        }
        // Through the middle of the rim: halfway between where it crossed the front and the back
        double middleU = Double.isNaN(crossBackU) ? crossFrontU : (crossFrontU + crossBackU) / 2;
        double penalty = 0;
        if (!Double.isNaN(middleU)) {
            penalty += CENTER_WEIGHT * Math.abs(middleU);
        }
        if (side < 1e8) {
            penalty += SIDE_WEIGHT * Math.max(0, MIN_SIDE_GAP - side);
        }
        return score * Math.exp(-penalty / PENALTY_SCALE);
    }

    // Across (u) where the last simulated ball crossed the front and back of the rim, NaN if it didn't
    private static double crossFrontU = Double.NaN, crossBackU = Double.NaN;
    // Rim-only gap (in / out) of the last simulated ball, and the RPM and heading of that flight, so a second
    // look at the same shot doesn't fly it again
    private static double lastHard;
    private static double lastFlownRpm = Double.NaN, lastFlownYaw = Double.NaN;

    // centerAim()'s answer, mirrored frame
    private static double hfRpm, hfYaw;

    // Aim first: heading from centerYaw, then the RPM window at that heading, into hfRpm / hfYaw. While moving the
    // heading depends a little on the RPM (the ball's flat speed), so it is worked out again for the RPM found and the
    // window checked there. False if no RPM goes in at the heading. rpmStep = first RPM step if rpm misses
    private static boolean centerAim(double rpm, double rpmStep) {
        double yaw = centerYaw(rpm);
        if (!rpmWindow(rpm, yaw, rpmStep)) {
            return false;
        }
        double again = centerYaw(hfRpm);
        if (Math.abs(again - yaw) > Math.toRadians(YAW_TOLERANCE_DEG)) {
            rpmWindow(hfRpm, again, 1);
        }
        double share = STEEP_BLEND_DEG > 0 ? (offAngleDeg() - STEEP_ANGLE_DEG) / STEEP_BLEND_DEG
                : offAngleDeg() > STEEP_ANGLE_DEG ? 1 : 0;
        share = Math.max(0, Math.min(1, share));
        if (share > 0) {
            double startYaw = hfYaw, startRpm = hfRpm;
            double startGap = hard(startRpm, startYaw);
            // The RPM window moves with the heading and the side gaps move with the RPM, so it is done again at the new
            // RPM (STEEP_ROUNDS)
            for (int round = 0; round < STEEP_ROUNDS; round++) {
                double balanced = balanceSides(hfRpm, hfYaw);
                if (Double.isNaN(balanced)) {
                    break;
                }
                double steepYaw = startYaw + share * (balanced - startYaw);
                if (hard(hfRpm, steepYaw) <= 0 || !rpmWindow(hfRpm, steepYaw, 1)) {
                    break;
                }
            }
            // Only if the closest edge ends up no closer than with the center aim
            if (!(hard(hfRpm, hfYaw) >= startGap)) {
                hfRpm = startRpm;
                hfYaw = startYaw;
            }
        }
        return true;
    }

    // HitChanceAim on: moves centerAim's answer (hfRpm / hfYaw) by the saved shift for this spot. If the whole shift
    // leaves less than HitChanceAim.MIN_GAP to the rim (moving shots can), the biggest part of it that doesn't.
    // 2026-12-18: all or nothing made the aim jump 2-5 deg back and forth standing still near that limit
    private static final double[] shift = new double[2];
    private static void hitChanceShift() {
        if (!HitChanceAim.isOn()) {
            return;
        }
        double du = px - HIVE_X, dv = py - rimMiddleY();
        HitChanceAim.lookup(Math.hypot(du, dv), Math.toDegrees(Math.atan2(Math.abs(du), Math.abs(dv))), shift);
        if (shift[0] == 0 && shift[1] == 0) {
            return;
        }
        double side = du >= 0 ? 1 : -1;
        double rpm0 = hfRpm, yaw0 = hfYaw;
        double use = 0;
        if (hard(rpm0 + shift[0], yaw0 + side * Math.toRadians(shift[1])) >= HitChanceAim.MIN_GAP) {
            use = 1;
        } else {
            // Halving steps between no shift and the whole shift
            double lo = 0, hi = 1;
            for (int i = 0; i < HitChanceAim.PARTIAL_STEPS; i++) {
                double mid = (lo + hi) / 2;
                if (hard(rpm0 + mid * shift[0], yaw0 + side * Math.toRadians(mid * shift[1])) >= HitChanceAim.MIN_GAP) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            use = lo;
        }
        hfRpm = rpm0 + use * shift[0];
        hfYaw = yaw0 + side * Math.toRadians(use * shift[1]);
    }

    // Middle of the rim along y (mirrored frame): its depth is tilted, so taken halfway between the lip and the peak
    static double rimMiddleY() {
        double lip = 1e9, peak = -1e9;
        for (double v : OPENING_V) {
            lip = Math.min(lip, v);
            peak = Math.max(peak, v);
        }
        double tilt = Math.toRadians(CELL_TILT_DEG);
        return (RIM_FRONT + RIM_BACK) / 2 * Math.cos(tilt) - (lip + peak) / 2 * Math.sin(tilt);
    }

    // PC only (HitChanceAim's table): share of the scatter samples z (rows of normal draws: launch angle, speed,
    // heading, RPM) that go in when shot standing from (x, y) at this RPM and field heading. Sd's in deg, fraction,
    // radians, RPM
    static double hitChance(double x, double y, double rpm, double yaw, double[][] z, double sdAng, double sdSpd,
                            double sdYaw, double sdRpm) {
        double sy = y >= 72 ? 1 : -1;
        setFrame(x, y, 0, 0, false);
        double mirrored = Math.atan2(Math.sin(yaw) * sy, Math.cos(yaw));
        int in = 0;
        for (double[] e : z) {
            double launch = Math.toRadians(LAUNCH_ANGLE_DEG + e[0] * sdAng);
            launchSin = Math.sin(launch);
            launchCos = Math.cos(launch);
            if (fly((rpm + e[3] * sdRpm) * (1 + e[1] * sdSpd), mirrored + e[2] * sdYaw, false) > 0) {
                in++;
            }
        }
        setFrame(x, y, 0, 0, false);
        // hard() must not take the last flight for one of its own
        lastFlownRpm = Double.NaN;
        return (double) in / z.length;
    }

    // Degrees the shooter is off straight in front of the CELL (mirrored frame, flat)
    private static double offAngleDeg() {
        double lip = 1e9, peak = -1e9;
        for (double v : OPENING_V) {
            lip = Math.min(lip, v);
            peak = Math.max(peak, v);
        }
        double rimY = (RIM_FRONT + RIM_BACK) / 2 * tiltCos - (lip + peak) / 2 * tiltSin;
        return Math.toDegrees(Math.atan2(Math.abs(HIVE_X - px), Math.abs(rimY - py)));
    }

    // Heading (mirrored frame) near yaw with the most room to the closer side (left or right edges), at this RPM: a
    // shot 1 deg each way picks the direction, then a golden section search up to STEEP_SEARCH_DEG that way (or within
    // 1 deg if neither side is better). A miss counts as no room. NaN if the start itself misses
    private static double balanceSides(double rpm, double yaw) {
        double f0 = sideRoom(rpm, yaw);
        if (f0 < -1e8) {
            return Double.NaN;
        }
        double step = Math.toRadians(1);
        double fp = sideRoom(rpm, yaw + step);
        double fm = sideRoom(rpm, yaw - step);
        double a, b;
        if (Math.max(fp, fm) <= f0) {
            a = yaw - step;
            b = yaw + step;
        } else {
            double dir = fp >= fm ? 1 : -1;
            a = yaw;
            b = yaw + dir * Math.toRadians(STEEP_SEARCH_DEG);
        }
        double best = yaw, bestRoom = f0;
        if (fp > bestRoom) { best = yaw + step; bestRoom = fp; }
        if (fm > bestRoom) { best = yaw - step; bestRoom = fm; }
        final double g = (Math.sqrt(5) - 1) / 2;
        double c = b - g * (b - a), d = a + g * (b - a);
        double fc = sideRoom(rpm, c), fd = sideRoom(rpm, d);
        for (int i = 0; i < STEEP_MAX_STEPS; i++) {
            if (fc > bestRoom) { best = c; bestRoom = fc; }
            if (fd > bestRoom) { best = d; bestRoom = fd; }
            if (fc >= fd) {
                b = d; d = c; fd = fc;
                c = b - g * (b - a);
                fc = sideRoom(rpm, c);
            } else {
                a = c; c = d; fc = fd;
                d = a + g * (b - a);
                fd = sideRoom(rpm, d);
            }
        }
        if (fc > bestRoom) { best = c; bestRoom = fc; }
        if (fd > bestRoom) { best = d; }
        return best;
    }

    // Room to the closer of the left and right edges for one shot, inches, -1e9 if it misses
    private static double sideRoom(double rpm, double yaw) {
        double diff = sideDifference(rpm, yaw);
        if (Double.isNaN(diff)) {
            return -1e9;
        }
        return Math.min(lastLeft, lastRight);
    }

    // Closest pass to the left edges minus to the right edges for one shot, inches. Left / right = edges with both
    // corners at u <= 0 / u >= 0 (sides and roof halves), not the bottom lip. NaN if the shot misses
    private static double sideDifference(double rpm, double yaw) {
        if (hard(rpm, yaw) <= 0) {
            return Double.NaN;
        }
        int n = Math.min(OPENING_U.length, OPENING_V.length);
        double left = 1e9, right = 1e9;
        for (int i = 0; i < n; i++) {
            if (isBottomEdge(i)) {
                continue;
            }
            double a = OPENING_U[i], b = OPENING_U[(i + 1) % n];
            if (a <= 1e-9 && b <= 1e-9 && Math.min(a, b) < -1e-9) {
                left = Math.min(left, edgeGap[i]);
            } else if (a >= -1e-9 && b >= -1e-9 && Math.max(a, b) > 1e-9) {
                right = Math.min(right, edgeGap[i]);
            }
        }
        lastLeft = left;
        lastRight = right;
        return left < 1e8 && right < 1e8 ? left - right : Double.NaN;
    }
    private static double lastLeft, lastRight;

    // Heading (mirrored frame) that sends the ball's flat path through the HIVE's center (u = 0) halfway through the
    // rim, where the peaked top is highest. Drag and lift don't turn the flat path, so it is a straight line along the
    // ball's flat speed (the shooter's at this RPM plus the robot's): no simulation needed. The rim is tilted, so where
    // its middle is along y depends on the height: taken halfway between the lip and the peak. On angled shots this
    // aims a little off the CELL's center line, toward where the ball is when it is in the rim
    private static double centerYaw(double rpm) {
        double lip = 1e9, peak = -1e9;
        for (double v : OPENING_V) {
            lip = Math.min(lip, v);
            peak = Math.max(peak, v);
        }
        double rimY = (RIM_FRONT + RIM_BACK) / 2 * tiltCos - (lip + peak) / 2 * tiltSin;
        double dx = HIVE_X - px, dy = rimY - py;
        double len = Math.max(1e-6, Math.hypot(dx, dy));
        dx /= len;
        dy /= len;
        // Shooter speed s along the heading, so that s + robot speed points along (dx, dy)
        double flat = BALL_SPEED_PER_RPM * rpm * launchCos;
        double along = dx * rvx + dy * rvy;
        double across = -dy * rvx + dx * rvy;
        double k = along + Math.sqrt(Math.max(0, flat * flat - across * across));
        return Math.atan2(k * dy - rvy, k * dx - rvx);
    }

    // RPM at RPM_WINDOW_POINT between the lowest and highest RPM that go in at this heading, into hfRpm / hfYaw. Starts
    // from rpm if it goes in, else the best gap near it. False (hfRpm / hfYaw unchanged) if no RPM goes in
    private static boolean rpmWindow(double rpm, double yaw, double rpmStep) {
        double c = hard(rpm, yaw);
        if (c <= 0) {
            rpm = bestRpm(yaw, rpm, rpmStep);
            c = hard(rpm, yaw);
            if (c <= 0) {
                return false;
            }
        }
        // Edges first tried where they were last time (from the RPM shot then)
        double low = windowEdge(yaw, rpm, c, rpm - lastBelow);
        double high = windowEdge(yaw, rpm, c, rpm + lastAbove);
        double r = low + (high - low) * RPM_WINDOW_POINT;
        lastBelow = Math.max(0.5, r - low);
        lastAbove = Math.max(0.5, high - r);
        hfRpm = r;
        hfYaw = yaw;
        return true;
    }

    // How far below and above the RPM shot the last window's edges were: where the next search starts
    private static double lastBelow = 7, lastAbove = 5;

    // One simulated shot, rim only (in or out), counted like the search's. The same shot twice in a row is flown once
    private static double hard(double rpm, double yaw) {
        if (rpm == lastFlownRpm && yaw == lastFlownYaw) {
            return lastHard;
        }
        shots++;
        lastFlownRpm = rpm;
        lastFlownYaw = yaw;
        return fly(rpm, yaw, false);
    }

    // Edge of the window: the RPM where shots at this heading stop going in, between inRpm (goes in, gap inGap) and
    // the guess. The guess is tried first; if it still goes in, steps on past it until a miss. Then false position
    // (Illinois) on the gap, which changes about evenly with RPM near the edge, to within RPM_TOLERANCE / 2
    private static double windowEdge(double yaw, double inRpm, double inGap, double guess) {
        int dir = guess > inRpm ? 1 : -1;
        double a = inRpm, fa = inGap;
        double b = guess, fb = hard(b, yaw);
        double step = 1;
        for (int i = 0; i < 6 && fb > 0; i++) {
            a = b;
            fa = fb;
            b = a + dir * step;
            fb = hard(b, yaw);
            step *= 2;
        }
        if (fb > 0) {
            return b;
        }
        int lastSide = 0;
        while (Math.abs(b - a) > RPM_TOLERANCE / 2 && shots < MAX_COLD_SHOTS) {
            double x = a + (b - a) * fa / (fa - fb);
            double fx = hard(x, yaw);
            if (Math.abs(fx) < 0.02) {
                return x;
            }
            if (fx > 0) {
                a = x;
                fa = fx;
                if (lastSide == 1) {
                    fb /= 2;
                }
                lastSide = 1;
            } else {
                b = x;
                fb = fx;
                if (lastSide == -1) {
                    fa /= 2;
                }
                lastSide = -1;
            }
        }
        return (a + b) / 2;
    }

    // Best search score over RPM at a fixed heading: steps out from rpm until it gets worse, then golden section
    private static double bestRpm(double yaw, double rpm, double step) {
        double b = rpm, fb = score(b, yaw);
        double a = b - step, fa = score(a, yaw);
        double c, fc;
        if (fa > fb) {
            // Downhill toward lower RPM
            c = b; fc = fb;
            b = a; fb = fa;
            for (int i = 0; i < 6; i++) {
                step *= 2;
                a = b - step;
                fa = score(a, yaw);
                if (fa <= fb) {
                    break;
                }
                c = b; fc = fb;
                b = a; fb = fa;
            }
        } else {
            c = b + step;
            fc = score(c, yaw);
            for (int i = 0; i < 6 && fc > fb; i++) {
                a = b; fa = fb;
                b = c; fb = fc;
                step *= 2;
                c = b + step;
                fc = score(c, yaw);
            }
        }
        // Golden section between a and c, b is the best so far
        final double g = 0.381966;
        while (c - a > RPM_TOLERANCE && shots < MAX_COLD_SHOTS) {
            boolean right = c - b > b - a;
            double x = right ? b + g * (c - b) : b - g * (b - a);
            double fx = score(x, yaw);
            if (fx > fb) {
                if (right) { a = b; } else { c = b; }
                b = x;
                fb = fx;
            } else {
                if (right) { c = x; } else { a = x; }
            }
        }
        return b;
    }

    // A side of the opening: an edge straight up the opening face (both corners at the same u)
    private static boolean isSideEdge(int i) {
        int n = Math.min(OPENING_U.length, OPENING_V.length);
        return Math.abs(OPENING_U[i] - OPENING_U[(i + 1) % n]) < 1e-6;
    }

    private static double edgeGap(int i, boolean soft) {
        return soft && isBottomEdge(i) ? edgeGap[i] - LIP_MARGIN : edgeGap[i];
    }

    // The bottom lip: the flat edge whose corners are both at the lowest v
    private static boolean isBottomEdge(int i) {
        int n = Math.min(OPENING_U.length, OPENING_V.length);
        int j = (i + 1) % n;
        double lowest = 1e9;
        for (int k = 0; k < n; k++) {
            lowest = Math.min(lowest, OPENING_V[k]);
        }
        return OPENING_V[i] <= lowest + 1e-6 && OPENING_V[j] <= lowest + 1e-6;
    }

    // Distance from (u, v) to the nearest edge of the opening outline
    private static double edgeDistance(double u, double v) {
        int n = Math.min(OPENING_U.length, OPENING_V.length);
        double best = 1e9;
        for (int i = 0; i < n; i++) {
            best = Math.min(best, segmentDistance(u, v, i));
        }
        return best;
    }

    // Distance from (u, v) to edge i of the opening outline (corner i to corner i + 1)
    private static double segmentDistance(double u, double v, int i) {
        double[] pu = OPENING_U, pv = OPENING_V;
        int j = (i + 1) % Math.min(pu.length, pv.length);
        double dx = pu[j] - pu[i], dy = pv[j] - pv[i];
        double len2 = dx * dx + dy * dy;
        double t = len2 > 0 ? ((u - pu[i]) * dx + (v - pv[i]) * dy) / len2 : 0;
        t = Math.max(0, Math.min(1, t));
        double ex = u - pu[i] - t * dx, ey = v - pv[i] - t * dy;
        return Math.sqrt(ex * ex + ey * ey);
    }

    private static boolean inside(double u, double v) {
        double[] pu = OPENING_U, pv = OPENING_V;
        int n = Math.min(pu.length, pv.length);
        boolean in = false;
        for (int i = 0, j = n - 1; i < n; j = i++) {
            if ((pv[i] > v) != (pv[j] > v) && u < (pu[j] - pu[i]) * (v - pv[i]) / (pv[j] - pv[i]) + pu[i]) {
                in = !in;
            }
        }
        return in;
    }
}
