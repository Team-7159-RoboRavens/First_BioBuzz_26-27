package org.firstinspires.ftc.teamcode.Shooter;

// Works out where to point the shooter and what RPM to use so the ball lands in our HIVE's CELL on the robot's side,
// including while the robot is moving. Everything is in Pedro coordinates: inches from the corner, (72, 72) is the center.
public class ShotCalculator {
    // ---------------- Tuning: ball flight ----------------
    // Angle the ball leaves the shooter at, degrees up from flat
    public static double LAUNCH_ANGLE_DEG = 70;
    // Ball speed leaving the shooter for each shooter RPM, in/s. Sets the flight time for moving shots: at 1.13 the
    // ball is in the air about 0.43 s at 32.7 in and 0.61 s at 46.2 in, and close shots go in near the top of the arc.
    // Lower it if moving shots land behind the opening (in the direction the robot moves), raise it if they land past it
    // Kept equal to ShotClearanceModel.BALL_SPEED_PER_RPM
    public static double BALL_SPEED_PER_RPM = 1.150;

    // ---------------- Tuning: RPM ----------------
    // Tested shots: distance ("dist" in teleop telemetry, inches) and the RPM that scored. Keep sorted by distance.
    // RPM is a straight line between the two nearest points, past the ends it follows the end slope
    // Distances are 0.38 in more than measured: the CAD shooter and Limelight offsets put the shooter that much further
    // from the HIVE for the same Limelight view
    public static double[] RPM_TABLE_DISTANCE = {33.08, 35.28, 46.58};
    public static double[] RPM_TABLE_RPM = {189, 191, 195};
    // Added to every shot. Raise if every shot lands short, lower if every shot goes long
    public static double RPM_OFFSET = 0;
    // Plus this many RPM at these distances (inches, sorted), a straight line between points and 0 outside them.
    // 2026-12-04: teleop close and far shots were good but 40-50 in landed a little low, so +2 at 45 in was added.
    // Back to 0: the ball speed refit (ShotClearanceModel.BALL_SPEED_PER_RPM 1.115) raises the model's RPM there
    // 2026-12-06 tripod video: at 73-80 in shots at the model RPM went in high or over the top, none short, so
    // 2026-12-06: the -3.3 (38-60 in) / -4 (78 in) trims went into the ball speed (now 1.150 with the raised lip), so 0
    // 2026-12-09: +1 at 52-60 in (0 at 45 and 70 in): 12-07 at 55 in one ball short on the lip, the next just over it
    // 2026-12-12: 55-62 in was 6 in / 5 long / 0 short on tagged teleop shots, so -1 from 55 in out (driver)
    public static double[] RPM_TRIM_DISTANCE = {45, 52, 55, 85, 90};
    public static double[] RPM_TRIM = {0, 1, -1, -1, 0};
    public static double MIN_RPM = 120;
    public static double MAX_RPM = 320;

    // ---------------- Clearance model ----------------
    // True = ShotClearanceModel picks the RPM and heading that keep the ball farthest from the opening's edges
    // (ball flight and opening shape, see that class). The table and plain aim are its starting guess, and are used
    // as they are if it finds no shot that goes in. False = the table and plain aim only
    public static boolean USE_CLEARANCE_MODEL = true;
    // The model places the shooter at the robot's heading if that is within this many degrees of the plain aim,
    // otherwise this far from the plain aim toward the robot's heading
    public static double MODEL_POSITION_MAX_TURN_DEG = 12;

    // ---------------- Tuning: aim point ----------------
    // Where the opening is. Our HIVE is this far from the center line along x (blue +x, red -x), inches
    public static double HIVE_X_FROM_CENTER = 12.75;
    // The CELL opening is this far from the field center along y on the robot's side, inches
    public static double CELL_Y_FROM_CENTER = 10.3;
    // When the shooter is off to one side of the opening, aim this many inches toward the other side for each unit of
    // tan(angle off straight). The opening has depth, so its middle as the ball sees it moves. Make it negative if
    // side shots miss on the far side instead
    public static double OPENING_SHIFT = 1.0;
    // Largest aim shift from the opening, inches
    public static double MAX_OPENING_SHIFT = 3;
    // Turns every shot this many degrees counterclockwise, for a shooter that pulls to one side
    // 5.71 deg was tuned with the old shooter / Limelight offsets, which put the shooter 1.15 in right of where it is
    // (as the Limelight sees it), that aimed another 1.4 deg left at 45 in. 7.1 kept the same teleop aim, but on
    // 2026-11-30 teleop shots at 7.1 landed about 4 in left at 40 in (atan(4 / 40) = 5.7 deg), so 1.4 was tried,
    // then 0 after the next teleop run. On 2026-12-04 shots landed a little right, about 2 in at 50 in (atan(2 / 50) = 2.3 deg).
    // Back to 0 on 2026-12-04 (driver): angled shots went to the far side, see ShotClearanceModel.CENTER_WEIGHT
    public static double AIM_TRIM_DEG = 0;

    // ---------------- Tuning: shooting while moving ----------------
    // Seconds from deciding to shoot until the ball leaves. The robot's position and speed are predicted this far ahead
    public static double RELEASE_DELAY = 0.15;
    // How much of the robot's speed is aimed against (1 = all of it, 0 = aim as if standing still).
    // Raise if moving shots land past the opening in the direction the robot moves, lower if they land behind it
    public static double VELOCITY_COMPENSATION = 1.0;
    // How much of the robot's acceleration is used for the RELEASE_DELAY prediction (0 to ignore it)
    public static double ACCELERATION_COMPENSATION = 1.0;
    // How much of the extra shooter speed from the robot turning is aimed against (0 to ignore it). The shooter is
    // off the robot's center, so while turning it moves sideways even when the center stands still
    public static double ROTATION_COMPENSATION = 1.0;
    // Share of the extra RPM the model asks for while moving (vs standing at the same spot) that is used. Aim is not
    // changed. 2026-12-07: moving shots went long, the model added 11-17 RPM at 40-47 in and ~30 in/s, ~0 under 35 in.
    // 1 = the model's full answer. Lower if moving shots still go long, raise if they go short
    public static double MOVING_RPM_SCALE = 0.5;
    // Robot speed (in/s, at the shooter) where MOVING_RPM_SCALE fully applies, less below it, none standing still
    public static double MOVING_RPM_FULL_SPEED = 8;

    // ---------------- Robot geometry ----------------
    // Shooter position from the robot center, measured in the direction the shooter points: forward and to the
    // left, inches. The shooter faces the robot's back, so this is 5.79 in toward the back and 3.67 in to the robot's
    // left (looking from the intake end). Ball center where it leaves the hood, from the robot CAD (2026-11-28)
    public static double SHOOTER_FORWARD = 5.79;
    public static double SHOOTER_LEFT = -3.67;
    // Pedro heading = shooter heading + this, the shooter points out the back of the robot
    public static double PEDRO_HEADING_OFFSET = Math.PI;

    public static class Shot {
        public boolean valid;
        // Pedro heading the robot should face, radians
        public double heading;
        public double rpm;
        // Flat distance from the shooter to the aim point, inches (the aim point moves with the robot's speed)
        public double distance;
        // Flat distance from the shooter to the opening itself, inches
        public double openingDistance;
        public double aimX;
        public double aimY;
        // Seconds the ball is expected to be in the air
        public double flightTime;
        // How fast the aim heading changes as the robot moves, rad/s counterclockwise, for the turn feedforward
        public double headingRate;
        // Clearance model's smallest gap from the ball to the opening's edge, inches, NaN when it isn't used
        public double clearance = Double.NaN;
        // True when the clearance model set the RPM and heading
        public boolean fromModel;
        // True when the model found no shot this time and the last good correction is held instead (MODEL_HOLD_SECONDS)
        public boolean modelHeld;
        // RPM taken off the model's moving answer (MOVING_RPM_SCALE), negative = added. The shoot check adds it back
        public double movingRpmCut;
    }

    /**
     * @param x robot center, Pedro inches
     * @param heading current Pedro heading, radians
     * @param vx robot field velocity, in/s
     * @param ax robot field acceleration, in/s^2
     * @param omega robot turn rate, rad/s counterclockwise
     * @param red true to aim at the red HIVE
     */
    public static Shot solve(double x, double y, double heading,
                             double vx, double vy, double ax, double ay, double omega, boolean red) {
        return solve(x, y, heading, vx, vy, ax, ay, omega, red, USE_CLEARANCE_MODEL);
    }

    // useModel false = the table RPM and plain aim only, much cheaper (the model simulates up to 70 shots, about 9 ms
    // a loop on the Control Hub). Teleop skips it while not aiming, when only the RPM is used to keep the flywheel ready
    public static Shot solve(double x, double y, double heading,
                             double vx, double vy, double ax, double ay, double omega, boolean red, boolean useModel) {
        return solve(x, y, heading, vx, vy, ax, ay, omega, red, useModel, false);
    }

    // The clearance model's last correction (RPM from its starting guess, heading from the plain aim), for
    // reuseLastModel. Only for teleop's single thread
    public static double MODEL_REUSE_SECONDS = 0.15;
    private static boolean lastModelValid = false, lastModelRed = false;
    private static double lastModelRpmOffset, lastModelYawOffset, lastModelClearance = Double.NaN;
    private static long lastModelNanos = 0;

    // reuseLastModel (with useModel false): applies the model's last correction to this call's plain aim if it was
    // made less than MODEL_REUSE_SECONDS ago, so teleop can run the model every other loop
    public static Shot solve(double x, double y, double heading, double vx, double vy, double ax, double ay,
                             double omega, boolean red, boolean useModel, boolean reuseLastModel) {
        return solve(x, y, heading, vx, vy, ax, ay, omega, red, useModel, reuseLastModel, false);
    }

    // When the model runs and finds no shot, the heading went back to the plain aim, a 12-20 deg jump that came and
    // went as the model flickered between "shot" and "no shot". With holdLastModel (teleop only) the last good
    // correction is kept on this call's plain aim for MODEL_HOLD_SECONDS, then faded out over MODEL_FADE_SECONDS.
    // 0 and 0 = the old jump
    public static double MODEL_HOLD_SECONDS = 0.25;
    public static double MODEL_FADE_SECONDS = 0.25;
    private static boolean haveHeldModel = false, heldModelRed = false;
    private static double heldRpmOffset, heldYawOffset;
    private static long heldModelNanos = 0;

    public static Shot solve(double x, double y, double heading, double vx, double vy, double ax, double ay,
                             double omega, boolean red, boolean useModel, boolean reuseLastModel,
                             boolean holdLastModel) {
        Thread me = Thread.currentThread();
        Thread building = builder;
        Thread background = buildThread;
        boolean isBuilder = building == me;
        if ((building != null && !isBuilder) || (background != null && background != me)) {
            useModel = false;
        }
        Shot shot = new Shot();
        double delay = RELEASE_DELAY;
        double accelX = ax * ACCELERATION_COMPENSATION;
        double accelY = ay * ACCELERATION_COMPENSATION;
        double[] r = new double[RELEASE_SIZE];
        release(x, y, heading, vx, vy, ax, ay, omega, r);
        double releaseX = r[RELEASE_X], releaseY = r[RELEASE_Y];
        double shooterX = r[SHOOTER_X], shooterY = r[SHOOTER_Y];
        double releaseVx = r[BALL_VX], releaseVy = r[BALL_VY];

        double targetX = 72 + (red ? -HIVE_X_FROM_CENTER : HIVE_X_FROM_CENTER);
        double side = releaseY >= 72 ? 1 : -1;
        double targetY = 72 + side * CELL_Y_FROM_CENTER;

        double tanOffAngle = (shooterX - targetX) / Math.max(1, Math.abs(shooterY - targetY));
        double shift = Math.max(-MAX_OPENING_SHIFT, Math.min(MAX_OPENING_SHIFT, OPENING_SHIFT * tanOffAngle));
        double openingX = targetX - shift;
        shot.openingDistance = length(openingX - shooterX, targetY - shooterY);

        // The ball keeps the shooter's speed, so aim at where the opening seems to be from the moving shooter.
        // Speed toward the HIVE shortens that distance, sideways speed moves the aim to the side. The RPM for the
        // shortened distance comes from the table, then the flight time from that RPM, repeated until they agree
        double aimX = openingX;
        double aimY = targetY;
        double distance = 0;
        double flightTime = 0;
        for (int i = 0; i < 10; i++) {
            distance = length(aimX - shooterX, aimY - shooterY);
            flightTime = flightTime(distance);
            if (Double.isNaN(flightTime)) {
                shot.valid = false;
                return shot;
            }
            aimX = openingX - releaseVx * flightTime;
            aimY = targetY - releaseVy * flightTime;
        }
        distance = length(aimX - shooterX, aimY - shooterY);

        // Turn so the shooter (off to the side of the center) lines up with the aim point
        double centerDx = aimX - releaseX;
        double centerDy = aimY - releaseY;
        double centerDistance = length(centerDx, centerDy);
        if (centerDistance <= Math.abs(SHOOTER_LEFT) + 1) {
            shot.valid = false;
            return shot;
        }
        double aimShooterHeading = Math.atan2(centerDy, centerDx) - Math.asin(SHOOTER_LEFT / centerDistance);
        shot.heading = aimShooterHeading + PEDRO_HEADING_OFFSET + Math.toRadians(AIM_TRIM_DEG);
        // The aim point stays put in the field while the speed holds, so the heading to it turns at this rate
        double moveVx = vx + accelX * delay;
        double moveVy = vy + accelY * delay;
        shot.headingRate = (centerDy * moveVx - centerDx * moveVy) / (centerDistance * centerDistance);

        double offset = rpmOffset(distance);
        double rpm = tableRPM(distance) + offset;
        // Shooter position at the heading it will shoot from: the robot's own heading when it is near the plain aim
        // (it is already turned to the model's aim, up to 7 deg from the plain aim on angled shots), otherwise the
        // plain aim. At the plain aim the shooter was placed up to 0.8 in toward the near side of where it really is
        double turn = Math.IEEEremainder(r[RELEASE_HEADING] - PEDRO_HEADING_OFFSET - Math.toRadians(AIM_TRIM_DEG)
                - aimShooterHeading, 2 * Math.PI);
        double maxTurn = Math.toRadians(MODEL_POSITION_MAX_TURN_DEG);
        double positionHeading = aimShooterHeading + Math.max(-maxTurn, Math.min(maxTurn, turn));
        double aimCos = Math.cos(positionHeading), aimSin = Math.sin(positionHeading);
        double modelX = releaseX + SHOOTER_FORWARD * aimCos - SHOOTER_LEFT * aimSin;
        double modelY = releaseY + SHOOTER_FORWARD * aimSin + SHOOTER_LEFT * aimCos;
        boolean haveTable = USE_CLEARANCE_MODEL && modelTable != null && !isBuilder;
        if (haveTable) {
            // The model's own standing RPM from the table built at init: used as is when not aiming (instead of the
            // tested table, 3-9 RPM above the refit model), and as the model's starting guess when aiming
            double offAngle = Math.toDegrees(Math.atan2(Math.abs(aimX - modelX), Math.abs(aimY - modelY)));
            rpm = modelTableRPM(distance, offAngle) + offset;
        }
        if (useModel) {
            // The table is for standing still, so the search widens with speed
            double rpmSearch = haveTable && MODEL_TABLE_RPM_SEARCH > 0
                    ? Math.min(ShotClearanceModel.RPM_SEARCH,
                            MODEL_TABLE_RPM_SEARCH + MODEL_TABLE_SEARCH_PER_SPEED * length(releaseVx, releaseVy))
                    : ShotClearanceModel.RPM_SEARCH;
            double guess = rpm - offset;
            ShotClearanceModel.Result model = ShotClearanceModel.solve(modelX, modelY, releaseVx, releaseVy,
                    guess, aimShooterHeading, red, rpmSearch);
            shot.clearance = model.clearance;
            long now = System.nanoTime();
            if (model.valid) {
                shot.fromModel = true;
                rpm = model.rpm + offset;
                shot.heading = model.yaw + PEDRO_HEADING_OFFSET + Math.toRadians(AIM_TRIM_DEG);
                if (holdLastModel) {
                    haveHeldModel = true;
                    heldModelRed = red;
                    heldRpmOffset = model.rpm - guess;
                    heldYawOffset = Math.IEEEremainder(model.yaw - aimShooterHeading, 2 * Math.PI);
                    heldModelNanos = now;
                }
            } else if (holdLastModel && haveHeldModel && heldModelRed == red) {
                // 1 while held, then down to 0 over the fade
                double age = (now - heldModelNanos) / 1e9;
                double share = age <= MODEL_HOLD_SECONDS ? 1
                        : MODEL_FADE_SECONDS > 0 ? 1 - (age - MODEL_HOLD_SECONDS) / MODEL_FADE_SECONDS : 0;
                if (share > 0) {
                    rpm += share * heldRpmOffset;
                    shot.heading = aimShooterHeading + share * heldYawOffset + PEDRO_HEADING_OFFSET
                            + Math.toRadians(AIM_TRIM_DEG);
                    shot.modelHeld = true;
                } else {
                    haveHeldModel = false;
                }
            }
            // Kept so the next call can reuse the model's correction instead of running it again
            lastModelValid = model.valid;
            lastModelRpmOffset = model.valid ? model.rpm - guess : 0;
            lastModelYawOffset = model.valid ? Math.IEEEremainder(model.yaw - aimShooterHeading, 2 * Math.PI) : 0;
            lastModelClearance = model.clearance;
            lastModelRed = red;
            lastModelNanos = System.nanoTime();
        } else if (reuseLastModel && lastModelValid && lastModelRed == red
                && System.nanoTime() - lastModelNanos < MODEL_REUSE_SECONDS * 1e9) {
            // The model's last correction from the guess RPM and plain aim, on this loop's plain aim
            rpm += lastModelRpmOffset;
            shot.heading = aimShooterHeading + lastModelYawOffset + PEDRO_HEADING_OFFSET + Math.toRadians(AIM_TRIM_DEG);
            shot.clearance = lastModelClearance;
            shot.fromModel = true;
        }
        // Moving: keep only MOVING_RPM_SCALE of the RPM change from the standing RPM at this spot (model table)
        double moveSpeed = length(releaseVx, releaseVy);
        if (haveTable && MOVING_RPM_SCALE != 1 && moveSpeed > 0) {
            double stillDistance = length(openingX - modelX, targetY - modelY);
            double stillAngle = Math.toDegrees(Math.atan2(Math.abs(openingX - modelX), Math.abs(targetY - modelY)));
            double stillRpm = modelTableRPM(stillDistance, stillAngle) + rpmOffset(stillDistance);
            double share = MOVING_RPM_FULL_SPEED > 0 ? Math.min(1, moveSpeed / MOVING_RPM_FULL_SPEED) : 1;
            shot.movingRpmCut = (1 - MOVING_RPM_SCALE) * share * (rpm - stillRpm);
            rpm -= shot.movingRpmCut;
        }
        shot.rpm = Math.max(MIN_RPM, Math.min(MAX_RPM, rpm));
        shot.distance = distance;
        shot.flightTime = flightTime;
        shot.aimX = aimX;
        shot.aimY = aimY;
        shot.valid = true;
        return shot;
    }

    // release() fills these places of its array
    private static final int RELEASE_X = 0, RELEASE_Y = 1, RELEASE_HEADING = 2, SHOOTER_X = 3, SHOOTER_Y = 4,
            BALL_VX = 5, BALL_VY = 6, RELEASE_SIZE = 7;

    // Robot center and heading, shooter position and the ball's added field speed when the ball leaves, RELEASE_DELAY
    // from now
    private static void release(double x, double y, double heading, double vx, double vy, double ax, double ay,
                                double omega, double[] out) {
        double delay = RELEASE_DELAY;
        double accelX = ax * ACCELERATION_COMPENSATION;
        double accelY = ay * ACCELERATION_COMPENSATION;
        // Where the robot is and how fast it goes when the ball leaves
        double releaseX = x + vx * delay + 0.5 * accelX * delay * delay;
        double releaseY = y + vy * delay + 0.5 * accelY * delay * delay;
        double centerVx = (vx + accelX * delay) * VELOCITY_COMPENSATION;
        double centerVy = (vy + accelY * delay) * VELOCITY_COMPENSATION;
        double releaseHeading = heading + omega * delay;
        // Shooter position when the ball leaves
        double shooterHeading = releaseHeading - PEDRO_HEADING_OFFSET;
        double cos = Math.cos(shooterHeading);
        double sin = Math.sin(shooterHeading);
        double offsetX = SHOOTER_FORWARD * cos - SHOOTER_LEFT * sin;
        double offsetY = SHOOTER_FORWARD * sin + SHOOTER_LEFT * cos;
        // The ball gets the shooter's speed, not the center's: turning swings the shooter around the center
        double spin = omega * ROTATION_COMPENSATION;
        out[RELEASE_X] = releaseX;
        out[RELEASE_Y] = releaseY;
        out[RELEASE_HEADING] = releaseHeading;
        out[SHOOTER_X] = releaseX + offsetX;
        out[SHOOTER_Y] = releaseY + offsetY;
        out[BALL_VX] = centerVx - spin * offsetY;
        out[BALL_VY] = centerVy + spin * offsetX;
    }

    // Simulates a ball fed now at this flywheel RPM with the robot's real heading (still turning at omega until it
    // leaves): ShotClearanceModel's gap to the closest edge of the opening, inches, negative = misses. Same inputs as
    // solve(). NaN when the model can't run here (turned off, or the RPM table is being built on another thread)
    public static double checkClearance(double x, double y, double heading, double vx, double vy, double ax,
                                        double ay, double omega, boolean red, double flywheelRPM) {
        Thread me = Thread.currentThread();
        Thread building = builder;
        Thread background = buildThread;
        if (!USE_CLEARANCE_MODEL || (building != null && building != me) || (background != null && background != me)) {
            return Double.NaN;
        }
        double[] r = new double[RELEASE_SIZE];
        release(x, y, heading, vx, vy, ax, ay, omega, r);
        // Undo what solve() adds to the model's answer: the RPM offset and trim, AIM_TRIM_DEG on the heading
        double yaw = r[RELEASE_HEADING] - PEDRO_HEADING_OFFSET - Math.toRadians(AIM_TRIM_DEG);
        double targetX = 72 + (red ? -HIVE_X_FROM_CENTER : HIVE_X_FROM_CENTER);
        double targetY = 72 + (r[RELEASE_Y] >= 72 ? 1 : -1) * CELL_Y_FROM_CENTER;
        double distance = length(targetX - r[SHOOTER_X], targetY - r[SHOOTER_Y]);
        return ShotClearanceModel.check(r[SHOOTER_X], r[SHOOTER_Y], r[BALL_VX], r[BALL_VY],
                flywheelRPM - rpmOffset(distance), yaw, red);
    }

    // RPM_OFFSET plus RPM_TRIM at this flat distance, inches
    public static double rpmOffset(double distance) {
        double[] d = RPM_TRIM_DISTANCE, t = RPM_TRIM;
        int n = Math.min(d.length, t.length);
        double trim = 0;
        if (n > 0 && distance >= d[0] && distance <= d[n - 1]) {
            for (int i = 0; i + 1 < n; i++) {
                if (distance <= d[i + 1]) {
                    double span = d[i + 1] - d[i];
                    trim = span > 0 ? t[i] + (t[i + 1] - t[i]) * (distance - d[i]) / span : t[i];
                    break;
                }
            }
            if (n == 1) {
                trim = t[0];
            }
        }
        return RPM_OFFSET + trim;
    }

    // ---------------- Model RPM table (built at init) ----------------
    // Robot center distances from the CELL and angles off straight in front it is built at, inches and degrees.
    // The model's standing RPM changes 1.4-4.4 RPM from straight on to 45 deg to the side, so the angle is kept
    public static double[] MODEL_TABLE_DISTANCES = {24, 30, 36, 42, 48, 54, 60, 66, 72, 80, 90, 100};
    public static double[] MODEL_TABLE_ANGLES = {0, 20, 40, 60};
    // With the table built, the model starts its search this many RPM either side of the table's RPM instead of
    // ShotClearanceModel.RPM_SEARCH. 0 = the full search. Replay of 2101 logged loops (2026-11-30): simulated shots per
    // loop avg 49 -> 34, p90 110 -> 50, max 148 -> 92. Average gap to the rim the same (2.7 in). 58 borderline loops
    // found a shot they didn't before, 16 lost one
    public static double MODEL_TABLE_RPM_SEARCH = 8;
    // Plus this many RPM per in/s of robot speed. 0.5 cost more and lost as many borderline shots, so 0
    public static double MODEL_TABLE_SEARCH_PER_SPEED = 0;
    // [angle][side 0 / 1][distance] = {shot distance, rpm}, null until buildModelTable()
    private static volatile double[][][][] modelTable = null;
    // The thread inside buildModelTable(), null otherwise. Its solves use the full model with the full search (not
    // an older table), every other thread's solves skip the model, since the model keeps state between solves
    private static volatile Thread builder = null;

    // Fills the model RPM table: the clearance model's RPM standing still and facing the CELL, both sides of straight
    // on, averaged. About 100 model solves, call at init (not in a loop). Uses the model settings at that moment
    public static synchronized void buildModelTable() {
        builder = Thread.currentThread();
        try {
            fillModelTable();
        } finally {
            builder = null;
        }
    }

    private static void fillModelTable() {
        // Settings it is built for: if SweepShotConfig switches them while this runs, the result is thrown away
        String madeFor = fingerprint();
        // The table is the model's own aim, without HitChanceAim's shift
        HitChanceAim.paused = true;
        try {
            fillModelTableRows(madeFor);
        } finally {
            HitChanceAim.paused = false;
        }
    }

    private static void fillModelTableRows(String madeFor) {
        double[] dists = MODEL_TABLE_DISTANCES;
        double[] angles = MODEL_TABLE_ANGLES;
        double[][][][] table = new double[angles.length][2][dists.length][2];
        // Blue, robot on the low side. Red and the other side are mirror images in the model
        double cellX = 72 + HIVE_X_FROM_CENTER;
        double cellY = 72 - CELL_Y_FROM_CENTER;
        for (int a = 0; a < angles.length; a++) {
            for (int side = 0; side < 2; side++) {
                double angle = Math.toRadians(angles[a]) * (side == 0 ? 1 : -1);
                for (int d = 0; d < dists.length; d++) {
                    double x = cellX + dists[d] * Math.sin(angle);
                    double y = cellY - dists[d] * Math.cos(angle);
                    double heading = Math.atan2(cellY - y, cellX - x) + PEDRO_HEADING_OFFSET;
                    // Twice: the first turns the robot to the model's aim, the second solves from there
                    Shot shot = solve(x, y, heading, 0, 0, 0, 0, 0, false, true);
                    if (shot.valid) {
                        shot = solve(x, y, shot.heading, 0, 0, 0, 0, 0, false, true);
                    }
                    table[a][side][d][0] = shot.valid ? shot.distance : Double.NaN;
                    table[a][side][d][1] = shot.valid ? shot.rpm - rpmOffset(shot.distance) : Double.NaN;
                }
            }
        }
        ShotClearanceModel.forget();
        if (madeFor.equals(fingerprint())) {
            modelTable = table;
        }
    }

    // Drops the table in use (SweepShotConfig.apply switched the settings). loadOrBuildModelTable() makes a new one
    public static void forgetModelTable() {
        modelTable = null;
        tableFromFile = false;
    }

    public static boolean isModelTableBuilt() {
        return modelTable != null;
    }

    // True if the table in use came from ModelRpmTableData (made on the PC) and still matches the settings
    private static volatile boolean tableFromFile = false;
    // True if ModelRpmTableData was made with different settings than now (run tools/gen_model_table.ps1)
    private static volatile boolean savedTableStale = false;

    public static boolean isTableFromFile() {
        return tableFromFile;
    }

    public static boolean isSavedTableStale() {
        return savedTableStale;
    }

    // At init: uses the table made on the PC if it was made with these exact settings (instant), otherwise builds it
    // in the background like buildModelTableInBackground()
    public static void loadOrBuildModelTable() {
        // One saved table per SweepShotConfig choice, the one made with the settings in use
        String now = fingerprint();
        double[][][][] saved = null;
        if (now.equals(ModelRpmTableData.FINGERPRINT)) {
            saved = ModelRpmTableData.TABLE;
        } else if (now.equals(ModelRpmTableDataSweep.FINGERPRINT)) {
            saved = ModelRpmTableDataSweep.TABLE;
        }
        boolean match = saved != null && saved.length == MODEL_TABLE_ANGLES.length;
        savedTableStale = !match;
        if (match) {
            modelTable = saved;
            tableFromFile = true;
            return;
        }
        tableFromFile = false;
        buildModelTableInBackground();
    }

    // Every setting in this class and ShotClearanceModel that could change the table, as one short code. The two only
    // used with a finished table are left out
    public static String fingerprint() {
        java.util.TreeMap<String, String> values = new java.util.TreeMap<>();
        for (Class<?> c : new Class<?>[]{ShotCalculator.class, ShotClearanceModel.class}) {
            for (java.lang.reflect.Field f : c.getDeclaredFields()) {
                int m = f.getModifiers();
                if (!java.lang.reflect.Modifier.isPublic(m) || !java.lang.reflect.Modifier.isStatic(m)
                        || java.lang.reflect.Modifier.isFinal(m)) {
                    continue;
                }
                String name = f.getName();
                if (name.equals("MODEL_TABLE_RPM_SEARCH") || name.equals("MODEL_TABLE_SEARCH_PER_SPEED")
                        || name.equals("USE_CLEARANCE_MODEL") || name.equals("MODEL_REUSE_SECONDS")
                        || name.equals("MODEL_HOLD_SECONDS") || name.equals("MODEL_FADE_SECONDS")
                        || name.equals("RPM_TRIM_DISTANCE") || name.equals("RPM_TRIM")
                        || name.equals("MOVING_RPM_SCALE") || name.equals("MOVING_RPM_FULL_SPEED")) {
                    continue;
                }
                try {
                    Object v = f.get(null);
                    String s;
                    if (v instanceof double[]) {
                        s = java.util.Arrays.toString((double[]) v);
                    } else if (v instanceof Double || v instanceof Integer || v instanceof Boolean) {
                        s = String.valueOf(v);
                    } else {
                        continue;
                    }
                    values.put(c.getSimpleName() + "." + name, s);
                } catch (IllegalAccessException e) {
                    // public, can't happen
                }
            }
        }
        // FNV-1a, 64 bit
        long h = 0xcbf29ce484222325L;
        for (java.util.Map.Entry<String, String> e : values.entrySet()) {
            String s = e.getKey() + "=" + e.getValue() + ";";
            for (int i = 0; i < s.length(); i++) {
                h ^= s.charAt(i);
                h *= 0x100000001b3L;
            }
        }
        return Long.toHexString(h);
    }

    // For the generator: the table just built
    static double[][][][] getModelTable() {
        return modelTable;
    }

    // The background thread from buildModelTableInBackground(), null when not running
    private static volatile Thread buildThread = null;

    // Builds the table on its own thread (about 2-3 s on the Control Hub), call at init. Does nothing if one is running
    public static synchronized void buildModelTableInBackground() {
        if (buildThread != null) {
            return;
        }
        Thread t = new Thread(() -> {
            try {
                buildModelTable();
            } finally {
                buildThread = null;
            }
        }, "ModelRpmTable");
        t.setDaemon(true);
        t.setPriority(Thread.MIN_PRIORITY);
        buildThread = t;
        t.start();
    }

    public static boolean isModelTableBuilding() {
        return buildThread != null;
    }

    // Model RPM table lookup: along each angle by shot distance, then between the two nearest angles. Falls back to
    // the tested table if it isn't built
    public static double modelTableRPM(double distance, double offAngleDeg) {
        double[][][][] table = modelTable;
        double[] angles = MODEL_TABLE_ANGLES;
        if (table == null || table.length != angles.length) {
            return tableRPM(distance);
        }
        int a = 0;
        while (a < angles.length - 2 && offAngleDeg > angles[a + 1]) {
            a++;
        }
        if (angles.length == 1) {
            return rayRPM(table[0], distance);
        }
        double f = (offAngleDeg - angles[a]) / (angles[a + 1] - angles[a]);
        f = Math.max(0, Math.min(1, f));
        return rayRPM(table[a], distance) * (1 - f) + rayRPM(table[a + 1], distance) * f;
    }

    // Average of the two sides of one angle, each a straight line between its points. Past the ends it follows the
    // tested table's slope: the model's own slope gets steep far out (280+ RPM past 100 in) where nothing was tested
    private static double rayRPM(double[][][] ray, double distance) {
        return (lineRPM(ray[0], distance) + lineRPM(ray[1], distance)) / 2;
    }

    private static double lineRPM(double[][] points, double distance) {
        int n = points.length;
        double first = points[0][0], last = points[n - 1][0];
        if (!Double.isNaN(first) && distance < first) {
            return points[0][1] + tableRPM(distance) - tableRPM(first);
        }
        if (!Double.isNaN(last) && distance > last) {
            return points[n - 1][1] + tableRPM(distance) - tableRPM(last);
        }
        int i = 0;
        while (i < n - 2 && distance > points[i + 1][0]) {
            i++;
        }
        double d0 = points[i][0], d1 = points[i + 1][0];
        if (Double.isNaN(d0) || Double.isNaN(d1) || d1 == d0) {
            return tableRPM(distance);
        }
        return points[i][1] + (points[i + 1][1] - points[i][1]) * (distance - d0) / (d1 - d0);
    }

    // RPM from the tested shots table for this distance
    public static double tableRPM(double distance) {
        double[] d = RPM_TABLE_DISTANCE;
        double[] r = RPM_TABLE_RPM;
        int n = Math.min(d.length, r.length);
        if (n == 0) {
            return MIN_RPM;
        }
        if (n == 1) {
            return r[0];
        }
        // Segment to use, the end ones are extended past the table
        int i = 0;
        while (i < n - 2 && distance > d[i + 1]) {
            i++;
        }
        double span = d[i + 1] - d[i];
        if (span == 0) {
            return r[i];
        }
        return r[i] + (r[i + 1] - r[i]) * (distance - d[i]) / span;
    }

    // Seconds the ball is in the air for this flat distance when shot at the table RPM, NaN if it can't be worked out
    public static double flightTime(double distance) {
        double rpm = Math.max(MIN_RPM, Math.min(MAX_RPM, tableRPM(distance) + rpmOffset(distance)));
        double flatSpeed = BALL_SPEED_PER_RPM * rpm * Math.cos(Math.toRadians(LAUNCH_ANGLE_DEG));
        if (distance <= 0 || flatSpeed <= 0) {
            return Double.NaN;
        }
        return distance / flatSpeed;
    }

    // Same as Math.hypot without its slow overflow handling, these are field distances in inches
    private static double length(double dx, double dy) {
        return Math.sqrt(dx * dx + dy * dy);
    }
}
