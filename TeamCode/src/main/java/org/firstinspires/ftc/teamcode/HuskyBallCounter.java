package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.dfrobot.HuskyLens;

import org.firstinspires.ftc.teamcode.Shooter.ShotClearanceModel;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

// Counts balls coming into the intake from the HuskyLens (color recognition), mounted centered on the roof, 60 deg down.
// HuskyLens only gives boxes, so:
// 1. Blocks that touch or nearly touch are merged into one cluster (a ball with holes can come out as several blocks,
//    balls touching come out as one block)
// 2. Each cluster's ball count is guessed from its size against one ball's size at that height in the image:
//    wider = side by side, taller = one behind the other. One ball's size and the spacing of a ball behind it come
//    from the real ball (the shooter's BALL_RADIUS) on the floor seen by the camera (height, tilt, field of view)
// 3. Clusters are followed frame to frame. When clusters merge or split their counts are handed on, so nothing counts twice
// 4. A cluster counts when its center passes the count line. If it later turns out to hold more balls, the extra counts
// 5. The camera can't see the last few inches before the roller. A ball that comes back out of there (bounced off the
//    roller, intake full, robot backed up) and goes back over the line takes a ball back off, at most as many as were
//    counted and then lost from view. It counts again if it goes back in
// Image is 320 x 240, y down. Tune with HuskyBallCountTest
public class HuskyBallCounter {
    // ---------------- Tuning ----------------
    public static final int IMAGE_WIDTH = 320;
    public static final int IMAGE_HEIGHT = 240;
    // Balls move down the image going in (camera looks forward and down, the far floor is at the top)
    public static boolean FLOW_DOWN = true;
    // Image y a cluster's center has to pass to count (tall bracket: about 6 in in front of the robot; lower leaves too
    // little floor below the line, so a ball behind another would be cut off at the bottom edge before it counts)
    public static double COUNT_LINE_Y = 160;
    // Center has to come back this far behind the line to take the count back off (ball spit out)
    public static double LINE_HYSTERESIS = 12;
    // Real ball, inches, and the height of its center while it rolls in (on the floor)
    public static double BALL_DIAMETER = 2 * ShotClearanceModel.BALL_RADIUS;
    public static double BALL_CENTER_HEIGHT = ShotClearanceModel.BALL_RADIUS;
    // Roof plate top above the floor, inches: the 2 mm plate sits on the front 1205 dual block mount over the transfer,
    // top 7.42 in up (robot CAD). X samples in HuskyBallCountTest fit this and the field of view
    public static double ROOF_HEIGHT = 7.42 + 2 / 25.4;
    // Lens center above the roof and camera tilt below level, from the tall bracket CAD (huskylens_mount_tall, over the
    // raised flower, lens 94 mm past the roof's front edge). The 60 deg bracket: 50.3 mm and 60, the 45 deg one: 42.0 mm and 45
    public static double LENS_ABOVE_ROOF = 177.8 / 25.4;
    public static double TILT_DEG = 55;
    // Horizontal field of view, deg. DFRobot doesn't publish it for the original HuskyLens: fitted by X samples
    public static double HFOV_DEG = 60;
    // Side by side balls are this many ball widths apart, one behind the other this many ball diameters apart on the floor
    public static double COL_SPACING = 1.0;
    public static double ROW_SPACING = 1.0;
    // Part of one more ball's size a cluster has to have past a whole number of balls to be called one more. Well above
    // the gaps MERGE_GAP_FRACTION can join, so two merged balls with a gap between them aren't called three
    public static double COL_EXTRA_FRACTION = 0.7;
    public static double ROW_EXTRA_FRACTION = 0.75;
    public static int MAX_COLS = 3;
    // 1 = side by side only. Moving balls come out 15-30% taller (motion blur, about 24 ms x speed), and two balls
    // touching diagonally make a 2x2 box, so rows over-counted. Balls one behind another are counted from the tracks
    // instead (regroup). 3 turns the row guess back on (2026-12-19 replay: 2 of 9 with the new regroup)
    public static int MAX_ROWS = 1;
    public static int MAX_PER_CLUSTER = 4;
    // Clusters smaller than this part of a ball, in both width and height, are noise
    public static double MIN_BALL_FRACTION = 0.35;
    // Blocks closer than this part of a ball are one cluster (separate balls merged by it are still counted by size)
    public static double MERGE_GAP_FRACTION = 0.3;
    // Color IDs that are balls, empty = every learned ID
    public static int[] BALL_IDS = {};
    // A cluster has to be seen this many frames in a row before its count is believed
    public static int CONFIRM_FRAMES = 2;
    // A cluster matches last frame's cluster if their boxes, moved by the cluster's speed, come within this part of a ball
    public static double MATCH_MARGIN_FRACTION = 0.6;
    // A cluster not seen this long is dropped. If it was moving fast enough to be past the line by now it counts
    public static double LOST_TIME = 0.2;
    // Smoothing of each cluster's speed (0..1, 1 = no smoothing)
    public static double VELOCITY_BLEND = 0.5;
    // Fastest believable speed, pixels per second
    public static double MAX_SPEED = 2000;
    // ----------------------------------------

    // A box in the image, left/top corner
    public static class Box {
        public final int id, left, top, width, height;

        public Box(int id, int left, int top, int width, int height) {
            this.id = id;
            this.left = left;
            this.top = top;
            this.width = width;
            this.height = height;
        }

        public double cx() {
            return left + width / 2.0;
        }

        public double cy() {
            return top + height / 2.0;
        }

        public int right() {
            return left + width;
        }

        public int bottom() {
            return top + height;
        }
    }

    // A merged cluster this frame and what it was guessed to be
    public static class Cluster {
        public final Box box;
        public final double ballPx, ballHeightPx;
        public final double cols, rows;
        public final int balls;
        public int trackId = -1;

        Cluster(Box box) {
            this.box = box;
            ballPx = ballPxAt(box.cy());
            ballHeightPx = ballHeightPxAt(box.cy());
            cols = 1 + (box.width - ballPx) / (ballPx * COL_SPACING);
            // Front ball touches the box bottom, back ball the box top: rows from how far apart they are on the floor
            double front = aheadWithBottomAt(box.bottom());
            double back = aheadWithTopAt(box.top);
            rows = 1 + (back - front) / (BALL_DIAMETER * ROW_SPACING);
            if (box.width < MIN_BALL_FRACTION * ballPx && box.height < MIN_BALL_FRACTION * ballHeightPx) {
                balls = 0;
            } else {
                int c = Math.min(MAX_COLS, roundUp(cols, COL_EXTRA_FRACTION));
                int r = Math.min(MAX_ROWS, roundUp(rows, ROW_EXTRA_FRACTION));
                balls = Math.min(MAX_PER_CLUSTER, c * r);
            }
        }

        private static int roundUp(double n, double extra) {
            return Math.max(1, (int) Math.floor(n - extra + 1));
        }
    }

    // A cluster followed over frames
    private static class Track {
        int id;
        Box box;
        double lastSeen, lastMoveTime;
        // Image y speed, pixels per second
        double vy;
        int frames;
        // Last CONFIRM_FRAMES ball guesses
        final int[] recent = new int[16];
        int recentCount;
        // Balls believed in it, and how many of those are already counted
        int est;
        int counted;
        // Its own center has been past the line (a back ball split off a counted cluster hasn't, it keeps its count)
        boolean seenPast;
        // Taken off the count while going back out during an outtake
        boolean outCounted;
        // First seen already past the line (a spat-out ball rolling back): never counts in
        boolean bornPast;

        double progress() {
            return toProgress(box.cy());
        }

        void addGuess(int balls) {
            int n = Math.max(1, Math.min(recent.length, CONFIRM_FRAMES));
            for (int i = Math.min(recentCount, n - 1); i > 0; i--) {
                recent[i] = recent[i - 1];
            }
            recent[0] = balls;
            recentCount = Math.min(n, recentCount + 1);
            if (recentCount >= n) {
                int min = Integer.MAX_VALUE;
                for (int i = 0; i < n; i++) {
                    min = Math.min(min, recent[i]);
                }
                // A box cut off by the image edge only looks smaller, so the biggest steady guess is kept
                est = Math.max(est, min);
            }
        }

        boolean confirmed() {
            return frames >= CONFIRM_FRAMES;
        }
    }

    private final List<Track> tracks = new ArrayList<>();
    private final List<Cluster> clusters = new ArrayList<>();
    private int nextId = 1;
    private int count = 0;
    private int countedIn = 0;
    private int takenBack = 0;

    // ---------------- Camera geometry ----------------
    // Lens above the ball centers, inches
    public static double lensAboveBalls() {
        return ROOF_HEIGHT + LENS_ABOVE_ROOF - BALL_CENTER_HEIGHT;
    }

    // Focal length in pixels
    public static double focalPx() {
        return IMAGE_WIDTH / 2.0 / Math.tan(Math.toRadians(HFOV_DEG) / 2);
    }

    // Floor distance ahead of the lens (along the camera's aim) of a ball whose center is at image y, middle column
    public static double floorDistanceAt(double y) {
        double down = Math.toRadians(TILT_DEG) + Math.atan((y - IMAGE_HEIGHT / 2.0) / focalPx());
        // Above the horizon: far away
        return lensAboveBalls() / Math.tan(Math.max(Math.toRadians(2), down));
    }

    // Image box of a ball this far ahead and this far right of the lens, inches (made-up frames in the tests too)
    public static Box ballBox(double ahead, double right) {
        double[] e = ballEdges(ahead, right);
        if (e == null) {
            // Under or behind the lens, out of view
            return new Box(1, 0, 100000, 0, 0);
        }
        return new Box(1, (int) Math.round(e[0]), (int) Math.round(e[1]),
                (int) Math.round(e[2] - e[0]), (int) Math.round(e[3] - e[1]));
    }

    // Left, top, right, bottom of a ball's image, unrounded. null when it's not in front of the lens
    public static double[] ballEdges(double ahead, double right) {
        double t = Math.toRadians(TILT_DEG), f = focalPx(), r = BALL_DIAMETER / 2;
        // Lens to ball center: right, ahead, up
        double[] p = {right, ahead, -lensAboveBalls()};
        double[] axis = {0, Math.cos(t), -Math.sin(t)};
        double[] imgDown = {0, -Math.sin(t), -Math.cos(t)};
        double len = Math.sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
        if (dot(p, axis) < 2 * r) {
            return null;
        }
        // Edges of the ball across the line of sight: sideways, and up/down in the image
        double[] side = {1, 0, 0};
        double[] vert = cross(p, side);
        double vl = Math.sqrt(dot(vert, vert));
        double minX = 1e9, maxX = -1e9, minY = 1e9, maxY = -1e9;
        for (int k = 0; k < 4; k++) {
            double[] e = k < 2 ? side : vert;
            double s = (k % 2 == 0 ? r : -r) / (k < 2 ? 1 : vl);
            double[] q = {p[0] + s * e[0], p[1] + s * e[1], p[2] + s * e[2]};
            // Edge seen from the lens: the silhouette is a bit wider than the ball, by len / sqrt(len^2 - r^2)
            double grow = len / Math.sqrt(Math.max(1e-6, len * len - r * r));
            double z = dot(q, axis);
            double x = IMAGE_WIDTH / 2.0 + f * (p[0] + (q[0] - p[0]) * grow) / z;
            double y = IMAGE_HEIGHT / 2.0 + f * (dot(p, imgDown) + (dot(q, imgDown) - dot(p, imgDown)) * grow) / z;
            minX = Math.min(minX, x);
            maxX = Math.max(maxX, x);
            minY = Math.min(minY, y);
            maxY = Math.max(maxY, y);
        }
        return new double[]{minX, minY, maxX, maxY};
    }

    // How far ahead a ball is whose box bottom / top is at image y (bottom and top move up the image going further out)
    public static double aheadWithBottomAt(double y) {
        return aheadWhere(y, true);
    }

    public static double aheadWithTopAt(double y) {
        return aheadWhere(y, false);
    }

    private static double aheadWhere(double y, boolean bottom) {
        double near = 0.1, far = 300;
        for (int i = 0; i < 40; i++) {
            double mid = (near + far) / 2;
            double[] e = ballEdges(mid, 0);
            double edge = e == null ? 1e9 : bottom ? e[3] : e[1];
            if (edge > y) {
                near = mid;
            } else {
                far = mid;
            }
        }
        return (near + far) / 2;
    }

    // Image y of the center of a ball this far ahead, middle column
    public static double ballCenterY(double ahead) {
        double t = Math.toRadians(TILT_DEG), h = lensAboveBalls();
        double z = ahead * Math.cos(t) + h * Math.sin(t);
        return IMAGE_HEIGHT / 2.0 + focalPx() * (-ahead * Math.sin(t) + h * Math.cos(t)) / z;
    }

    // One ball's width and height in pixels with its center at image y
    public static double ballPxAt(double y) {
        double[] e = ballEdges(floorDistanceAt(y), 0);
        return e == null ? IMAGE_WIDTH : Math.max(4, e[2] - e[0]);
    }

    public static double ballHeightPxAt(double y) {
        double[] e = ballEdges(floorDistanceAt(y), 0);
        return e == null ? IMAGE_HEIGHT : Math.max(4, e[3] - e[1]);
    }

    private static double dot(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    private static double[] cross(double[] a, double[] b) {
        return new double[]{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    }

    // How far along the way in, in pixels, larger = further in
    private static double toProgress(double y) {
        return FLOW_DOWN ? y : IMAGE_HEIGHT - y;
    }

    // Call every loop. reversing = intake running out, nothing new counts (a ball going back over the line still comes off)
    public void update(HuskyLens.Block[] blocks, double now, boolean reversing) {
        List<Box> boxes = new ArrayList<>();
        if (blocks != null) {
            for (HuskyLens.Block b : blocks) {
                boxes.add(new Box(b.id, b.left, b.top, b.width, b.height));
            }
        }
        update(boxes, now, reversing);
    }

    public void update(List<Box> boxes, double now, boolean reversing) {
        clusters.clear();
        for (Box b : mergeBlocks(boxes)) {
            Cluster c = new Cluster(b);
            if (c.balls > 0) {
                clusters.add(c);
            }
        }

        // Track i and cluster j are linked when the track's box, moved by its speed, comes near the cluster
        int nt = tracks.size(), nc = clusters.size();
        int[] parent = new int[nt + nc];
        for (int i = 0; i < parent.length; i++) {
            parent[i] = i;
        }
        boolean[] trackLinked = new boolean[nt];
        boolean[] clusterLinked = new boolean[nc];
        for (int i = 0; i < nt; i++) {
            Track t = tracks.get(i);
            double shift = t.vy * Math.max(0, now - t.lastSeen);
            double margin = MATCH_MARGIN_FRACTION * ballPxAt(t.box.cy());
            for (int j = 0; j < nc; j++) {
                Box c = clusters.get(j).box;
                if (t.box.left - margin <= c.right() && c.left <= t.box.right() + margin
                        && t.box.top + shift - margin <= c.bottom() && c.top <= t.box.bottom() + shift + margin) {
                    union(parent, i, nt + j);
                    trackLinked[i] = true;
                    clusterLinked[j] = true;
                }
            }
        }

        List<Track> next = new ArrayList<>();
        boolean[] done = new boolean[nt + nc];
        for (int root = 0; root < nt + nc; root++) {
            if (find(parent, root) != root || done[root]) {
                continue;
            }
            done[root] = true;
            List<Track> group = new ArrayList<>();
            List<Cluster> groupClusters = new ArrayList<>();
            for (int k = 0; k < nt + nc; k++) {
                if (find(parent, k) == root) {
                    if (k < nt) {
                        group.add(tracks.get(k));
                    } else {
                        groupClusters.add(clusters.get(k - nt));
                    }
                }
            }
            if (groupClusters.isEmpty()) {
                // Not seen this frame
                for (Track t : group) {
                    if (now - t.lastSeen < LOST_TIME) {
                        next.add(t);
                    } else {
                        drop(t, now, reversing);
                    }
                }
            } else if (group.isEmpty()) {
                for (Cluster c : groupClusters) {
                    next.add(newTrack(c, now));
                }
            } else if (group.size() == 1 && groupClusters.size() == 1) {
                Track t = group.get(0);
                Cluster c = groupClusters.get(0);
                follow(t, c.box, now);
                t.addGuess(c.balls);
                c.trackId = t.id;
                next.add(t);
            } else {
                next.addAll(regroup(group, groupClusters, now));
            }
        }
        tracks.clear();
        tracks.addAll(next);

        double line = toProgress(COUNT_LINE_Y);
        int hidden = getHidden();
        for (Track t : tracks) {
            if (t.lastSeen != now) {
                continue;
            }
            double p = t.progress();
            if (p >= line) {
                t.seenPast = true;
            }
            if (!reversing && !t.bornPast && t.confirmed() && p >= line && t.est > t.counted) {
                add(t.est - t.counted);
                t.counted = t.est;
            } else if (t.seenPast && p < line - LINE_HYSTERESIS && (t.counted > 0 || t.confirmed())) {
                // Went back out over the line: its own counted balls come off, and the rest of it came back out of
                // the blind spot in front of the roller (counted, then lost from view), so it comes off those
                int back = t.counted;
                if (!t.outCounted && t.confirmed()) {
                    int more = Math.min(Math.max(0, t.est - t.counted), hidden);
                    hidden -= more;
                    back += more;
                }
                takeBack(back);
                t.counted = 0;
                t.outCounted = true;
                // Behind the line now: counts again if it goes back in
                t.seenPast = false;
                t.bornPast = false;
            }
        }
    }

    // Balls counted in that are out of view: under the roller, or in the blind spot between the image bottom and the
    // roller. A ball coming back out of there can only take back one of these
    public int getHidden() {
        int seen = 0;
        for (Track t : tracks) {
            seen += t.counted;
        }
        return Math.max(0, count - seen);
    }

    // Clusters merged or split: balls stay with the tracks they came from (2026-12-19, replay of the 12-18 test 6 -> 8 of 9).
    // A track whose predicted box touches no piece has left (under the roller) or is hidden: it stays a lost track and
    // keeps its own count, so it isn't handed to the ball behind it. Merging pieces hold as many balls as the tracks
    // going in, because two balls with a gap make the same box as three touching. A split can show balls that were
    // hidden, never fewer. Counted balls go to pieces whose front edge is past the line, front first
    private List<Track> regroup(List<Track> group, List<Cluster> groupClusters, double now) {
        List<Track> out = new ArrayList<>();
        List<Track> alive = new ArrayList<>();
        for (Track t : group) {
            double shift = t.vy * Math.max(0, now - t.lastSeen);
            double m = 0.3 * ballPxAt(t.box.cy());
            boolean hit = false;
            for (Cluster c : groupClusters) {
                hit |= t.box.left - m <= c.box.right() && c.box.left <= t.box.right() + m
                        && t.box.top + shift - m <= c.box.bottom() && c.box.top <= t.box.bottom() + shift + m;
            }
            if (hit) {
                alive.add(t);
            } else if (now - t.lastSeen < LOST_TIME) {
                out.add(t);
            }
        }
        if (alive.isEmpty()) {
            for (Cluster c : groupClusters) {
                out.add(newTrack(c, now));
            }
            return out;
        }
        int poolEst = 0, poolCounted = 0, frames = 0;
        double vy = 0;
        boolean outCounted = false, bornPast = true;
        for (Track t : alive) {
            outCounted |= t.outCounted;
            bornPast &= t.bornPast;
            poolEst += t.est;
            poolCounted += t.counted;
            frames = Math.max(frames, t.frames);
            vy += t.vy;
        }
        vy /= alive.size();
        // Front first
        Collections.sort(groupClusters, (a, b) -> Double.compare(toProgress(b.box.cy()), toProgress(a.box.cy())));
        int n = groupClusters.size();
        int[] est = new int[n];
        int measured = 0;
        boolean entryCut = false;
        for (int i = 0; i < n; i++) {
            Cluster c = groupClusters.get(i);
            est[i] = c.balls;
            measured += c.balls;
            entryCut |= FLOW_DOWN ? c.box.top <= 1 : c.box.bottom() >= IMAGE_HEIGHT - 1;
        }
        int total = n <= alive.size() && !entryCut ? poolEst : Math.max(measured, poolEst);
        int sum = measured;
        while (sum < total) {
            // Hidden at the back (entry side)
            est[n - 1]++;
            sum++;
        }
        while (sum > total) {
            int k = 0;
            for (int i = 1; i < n; i++) {
                if (est[i] > est[k]) {
                    k = i;
                }
            }
            if (est[k] <= 1) {
                break;
            }
            est[k]--;
            sum--;
        }
        double line = toProgress(COUNT_LINE_Y);
        for (int i = 0; i < n; i++) {
            Cluster c = groupClusters.get(i);
            Track t = new Track();
            t.id = nextId++;
            t.box = c.box;
            t.lastSeen = now;
            t.lastMoveTime = now;
            t.vy = vy;
            t.frames = frames + 1;
            t.outCounted = outCounted;
            t.bornPast = bornPast;
            // Already believed, no waiting
            t.est = est[i];
            double front = FLOW_DOWN ? c.box.bottom() : IMAGE_HEIGHT - c.box.top;
            int give = front >= line ? Math.min(poolCounted, t.est) : 0;
            if (i == n - 1 && poolCounted - give > 0) {
                // Counted balls that went back over the line stay on the back piece
                give = poolCounted;
            }
            t.counted = give;
            poolCounted -= give;
            t.est = Math.max(t.est, t.counted);
            c.trackId = t.id;
            out.add(t);
        }
        return out;
    }

    private Track newTrack(Cluster c, double now) {
        Track t = new Track();
        t.id = nextId++;
        t.box = c.box;
        t.lastSeen = now;
        t.lastMoveTime = now;
        t.frames = 1;
        // First seen already past the line: a ball spat out from under the roller rolling back, not a new one
        t.bornPast = toProgress(c.box.cy()) >= toProgress(COUNT_LINE_Y);
        t.addGuess(c.balls);
        c.trackId = t.id;
        return t;
    }

    private void follow(Track t, Box b, double now) {
        double dt = now - t.lastMoveTime;
        boolean moved = b.top != t.box.top || b.height != t.box.height;
        // The same frame can be read more than once, only real changes go into the speed
        if (moved && dt > 1e-3) {
            double v = (b.cy() - t.box.cy()) / dt;
            v = Math.max(-MAX_SPEED, Math.min(MAX_SPEED, v));
            t.vy += VELOCITY_BLEND * (v - t.vy);
            t.lastMoveTime = now;
        } else if (dt > 0.3) {
            t.vy = 0;
            t.lastMoveTime = now;
        }
        t.box = b;
        t.lastSeen = now;
        t.frames++;
    }

    // Lost: counts if it was going fast enough to be past the line by now (went under the roller or out of view)
    private void drop(Track t, double now, boolean reversing) {
        double moved = (FLOW_DOWN ? t.vy : -t.vy) * (now - t.lastSeen);
        double p = t.progress() + Math.max(0, moved);
        if (!reversing && !t.bornPast && t.confirmed() && p >= toProgress(COUNT_LINE_Y) && t.est > t.counted) {
            add(t.est - t.counted);
        }
    }

    private void add(int n) {
        count += n;
        countedIn += n;
    }

    private void takeBack(int n) {
        count = Math.max(0, count - n);
        takenBack += n;
    }

    // Blocks that overlap or nearly touch become one box
    static List<Box> mergeBlocks(List<Box> boxes) {
        List<Box> in = new ArrayList<>();
        for (Box b : boxes) {
            if (isBallId(b.id) && b.width > 0 && b.height > 0) {
                in.add(b);
            }
        }
        int n = in.size();
        int[] parent = new int[n];
        for (int i = 0; i < n; i++) {
            parent[i] = i;
        }
        for (int i = 0; i < n; i++) {
            for (int j = i + 1; j < n; j++) {
                Box a = in.get(i), b = in.get(j);
                double gap = MERGE_GAP_FRACTION * ballPxAt((a.cy() + b.cy()) / 2);
                if (a.left - gap <= b.right() && b.left - gap <= a.right()
                        && a.top - gap <= b.bottom() && b.top - gap <= a.bottom()) {
                    union(parent, i, j);
                }
            }
        }
        List<Box> out = new ArrayList<>();
        for (int r = 0; r < n; r++) {
            if (find(parent, r) != r) {
                continue;
            }
            int l = Integer.MAX_VALUE, t = Integer.MAX_VALUE, rt = Integer.MIN_VALUE, bt = Integer.MIN_VALUE;
            int id = in.get(r).id;
            for (int k = 0; k < n; k++) {
                if (find(parent, k) == r) {
                    Box b = in.get(k);
                    l = Math.min(l, b.left);
                    t = Math.min(t, b.top);
                    rt = Math.max(rt, b.right());
                    bt = Math.max(bt, b.bottom());
                }
            }
            out.add(new Box(id, l, t, rt - l, bt - t));
        }
        return out;
    }

    private static boolean isBallId(int id) {
        if (BALL_IDS == null || BALL_IDS.length == 0) {
            return true;
        }
        for (int b : BALL_IDS) {
            if (b == id) {
                return true;
            }
        }
        return false;
    }

    private static int find(int[] parent, int i) {
        while (parent[i] != i) {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        return i;
    }

    private static void union(int[] parent, int a, int b) {
        parent[find(parent, a)] = find(parent, b);
    }

    // Starts over at 0 and forgets everything in view
    public void reset() {
        tracks.clear();
        clusters.clear();
        count = 0;
        countedIn = 0;
        takenBack = 0;
    }

    // Balls in, after any taken back. No cap: the point is to see a 5th ball
    public int getCount() {
        return count;
    }

    // Every ball counted going in, and every ball taken back off going out
    public int getCountedIn() {
        return countedIn;
    }

    public int getTakenBack() {
        return takenBack;
    }

    // This frame's clusters, for telemetry and logs
    public List<Cluster> getClusters() {
        return clusters;
    }

    public int getTrackCount() {
        return tracks.size();
    }
}
