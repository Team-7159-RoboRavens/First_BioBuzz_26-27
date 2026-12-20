package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.dfrobot.HuskyLens;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

// Counts balls going into the intake from the HuskyLens, ball by ball, where they leave the image (2026-12-19).
// HuskyBallCounter counts at a line in the middle of the image, so it also counts balls the robot only drives past,
// and a heap at a flower flips back and forth over the line. This one:
// 1. Splits each cluster (HuskyBallCounter's merge and size guess) into single balls side by side, and follows each
//    ball from picture to picture. HuskyLens repeats a picture for several loops, so speed only comes from real moves
// 2. A ball counts when it leaves through the bottom of the image (towards the roller) while the intake runs in.
//    Balls still in front when the robot leaves never left through the bottom, so they never count
// 3. A ball that left through the bottom with the intake off waits in the blind spot in front of the roller: it
//    counts if the intake then runs PULL_TIME, and is forgotten once the robot has moved WAIT_TRAVEL away
// 4. A ball that comes up out of the bottom (bounced off the roller, robot backing away) takes one off: first from
//    the waiting balls, then from the count. One first seen at the bottom and lost there never counts
// 5. A ball lost mid-image next to another is hidden behind it: it rides along, and counts when that one leaves
// No top on the count: the point is to see a 5th ball. Python copy and tuning: tools/husky_flow.py
public class HuskyFlowCounter {
    // ---------------- Tuning ----------------
    // Bottom of a ball this close to the image bottom = in the exit band, px
    public static double EXIT_BAND = 8;
    // A ball not seen this long is dropped (in the exit band it left through the bottom)
    public static double LOST_TIME = 0.4;
    // A ball matches a track within this many ball widths of it
    public static double MATCH_BALLS = 0.8;
    // Up / down distance counts this much of side to side when matching (balls move along the image, fast ones
    // about a ball width per picture)
    public static double Y_WEIGHT = 0.8;
    // Pictures a ball has to be seen before it can count
    public static int CONFIRM_FRAMES = 2;
    // A ball leaving through the bottom counts if the intake ran in within this long
    public static double INTAKE_GRACE = 0.3;
    // Waiting balls count once the intake runs in this long
    public static double PULL_TIME = 0.3;
    // ...and are forgotten once the robot moved this far, inches (or after WAIT_TIME, s, with no speed)
    public static double WAIT_TRAVEL = 6.0;
    public static double WAIT_TIME = 1.5;
    // A ball first seen in the exit band has to come up this far, px, to be a ball coming back out
    public static double RETURN_PX = 40;
    // Blocks shorter than this part of a ball, not at the bottom edge, are dropped (flat strips, 0 = off)
    public static double THIN_FRACTION = 0.3;
    // A ball lost mid-image within this many ball widths of another rides along with it (0 = off)
    public static double OCCLUDE_BALLS = 1.5;
    // ----------------------------------------

    private static final int H = HuskyBallCounter.IMAGE_HEIGHT;

    private static class Ball {
        // travel = robot travel when last seen
        double x, y, bottom, w, vx, vy, last, moved, bornY, travel;
        int frames, hidden;
        boolean bornExit, returned, above;
    }

    // One single ball seen this picture
    private static class Seen {
        final double x, y, bottom, w;

        Seen(double x, double y, double bottom, double w) {
            this.x = x;
            this.y = y;
            this.bottom = bottom;
            this.w = w;
        }
    }

    private static class Pair implements Comparable<Pair> {
        final double d;
        final int i, j;

        Pair(double d, int i, int j) {
            this.d = d;
            this.i = i;
            this.j = j;
        }

        @Override
        public int compareTo(Pair o) {
            int c = Double.compare(d, o.d);
            if (c != 0) {
                return c;
            }
            return i != o.i ? Integer.compare(i, o.i) : Integer.compare(j, o.j);
        }
    }

    private List<Ball> balls = new ArrayList<>();
    // Time and robot travel when each waiting ball left
    private final List<double[]> waiting = new ArrayList<>();
    private int count, countedIn, takenBack;
    private double travel, lastT = Double.NaN, intakeOnSince = Double.NaN, lastIntakeIn = -1e9;

    // Starts over at 0 and forgets everything in view
    public void reset() {
        balls = new ArrayList<>();
        waiting.clear();
        count = countedIn = takenBack = 0;
        travel = 0;
        lastT = Double.NaN;
        intakeOnSince = Double.NaN;
        lastIntakeIn = -1e9;
    }

    // Call every loop. intake: 1 running in, 0 off, -1 running out. robotSpeed: in/s, NaN if unknown
    public void update(HuskyLens.Block[] blocks, double now, int intake, double robotSpeed) {
        List<HuskyBallCounter.Box> boxes = new ArrayList<>();
        if (blocks != null) {
            for (HuskyLens.Block b : blocks) {
                boxes.add(new HuskyBallCounter.Box(b.id, b.left, b.top, b.width, b.height));
            }
        }
        update(boxes, now, intake, robotSpeed);
    }

    public void update(List<HuskyBallCounter.Box> boxes, double now, int intake, double robotSpeed) {
        double dt = Double.isNaN(lastT) ? 0 : Math.max(0, now - lastT);
        lastT = now;
        boolean speedKnown = !Double.isNaN(robotSpeed);
        if (speedKnown) {
            travel += robotSpeed * dt;
        }
        if (intake > 0) {
            lastIntakeIn = now;
            if (Double.isNaN(intakeOnSince)) {
                intakeOnSince = now;
            }
        } else {
            intakeOnSince = Double.NaN;
        }

        List<Seen> seen = split(boxes);
        // Nearest pairs first. Predict from the last real move, and also accept the ball where it was (the picture
        // may not have changed yet)
        List<Pair> pairs = new ArrayList<>();
        for (int i = 0; i < balls.size(); i++) {
            Ball b = balls.get(i);
            double age = now - b.moved;
            double px = b.x + b.vx * age, py = b.y + b.vy * age;
            for (int j = 0; j < seen.size(); j++) {
                Seen s = seen.get(j);
                double d = Math.min(Math.hypot(s.x - px, Y_WEIGHT * (s.y - py)),
                        Math.hypot(s.x - b.x, Y_WEIGHT * (s.y - b.y))) / s.w;
                if (d <= MATCH_BALLS) {
                    pairs.add(new Pair(d, i, j));
                }
            }
        }
        Collections.sort(pairs);
        boolean[] usedB = new boolean[balls.size()];
        boolean[] usedS = new boolean[seen.size()];
        for (Pair p : pairs) {
            if (usedB[p.i] || usedS[p.j]) {
                continue;
            }
            usedB[p.i] = true;
            usedS[p.j] = true;
            Ball b = balls.get(p.i);
            Seen s = seen.get(p.j);
            if (s.x != b.x || s.y != b.y) {
                // Speed only from real moves (a repeated picture isn't a stop)
                double age = Math.max(1e-3, now - b.moved);
                double vx = (s.x - b.x) / age, vy = (s.y - b.y) / age;
                boolean first = b.vx == 0 && b.vy == 0;
                b.vx = first ? vx : b.vx + 0.5 * (vx - b.vx);
                b.vy = first ? vy : b.vy + 0.5 * (vy - b.vy);
                b.moved = now;
            } else if (now - b.moved > 0.3) {
                b.vx = 0;
                b.vy = 0;
            }
            b.x = s.x;
            b.y = s.y;
            b.bottom = s.bottom;
            b.w = s.w;
            b.last = now;
            b.travel = travel;
            b.frames++;
            b.above |= s.bottom < H - EXIT_BAND;
            // Came back up out of the bottom: a ball that wasn't in after all
            if (b.bornExit && !b.returned && b.frames >= CONFIRM_FRAMES && b.bornY - s.y >= RETURN_PX) {
                b.returned = true;
                ballCameBack();
            }
        }

        List<Ball> keep = new ArrayList<>();
        List<Ball> gone = new ArrayList<>();
        for (int i = 0; i < balls.size(); i++) {
            Ball b = balls.get(i);
            if (usedB[i] || now - b.last < LOST_TIME) {
                keep.add(b);
            } else {
                gone.add(b);
            }
        }
        for (Ball b : gone) {
            // Gone through the bottom if it was last in the exit band, or heading there
            double pred = b.bottom + Math.max(0, b.vy) * (b.last - b.moved + 0.12);
            if (b.frames >= CONFIRM_FRAMES && b.above && (b.bottom >= H - EXIT_BAND || pred >= H)) {
                for (int k = 0; k < 1 + b.hidden; k++) {
                    ballLeftBottom(b, now, intake);
                }
                continue;
            }
            // Lost mid-image next to another ball: hidden behind it
            Ball host = nearest(keep, b.x, b.y, b.w, now, false);
            if (host != null && b.frames >= CONFIRM_FRAMES) {
                host.hidden += 1 + b.hidden;
            }
        }
        for (int j = 0; j < seen.size(); j++) {
            if (usedS[j]) {
                continue;
            }
            Seen s = seen.get(j);
            Ball host = nearest(keep, s.x, s.y, s.w, now, true);
            int frames0 = 1;
            if (host != null) {
                // A hidden ball showing again: already known, not new
                host.hidden--;
                frames0 = CONFIRM_FRAMES;
            }
            Ball b = new Ball();
            b.x = s.x;
            b.y = s.y;
            b.bottom = s.bottom;
            b.w = s.w;
            b.last = now;
            b.moved = now;
            b.travel = travel;
            b.frames = frames0;
            b.above = s.bottom < H - EXIT_BAND;
            b.bornExit = s.bottom >= H - EXIT_BAND && frames0 == 1;
            b.bornY = s.y;
            keep.add(b);
        }
        balls = keep;

        // Waiting balls: pulled in by the intake, or the robot left them behind
        if (!waiting.isEmpty() && !Double.isNaN(intakeOnSince) && now - intakeOnSince >= PULL_TIME) {
            add(waiting.size());
            waiting.clear();
        }
        for (int k = waiting.size() - 1; k >= 0; k--) {
            double[] w = waiting.get(k);
            boolean stay = speedKnown ? Math.abs(travel - w[1]) < WAIT_TRAVEL : now - w[0] < WAIT_TIME;
            if (!stay) {
                waiting.remove(k);
            }
        }
    }

    // Single balls (side by side across each cluster) from this picture's blocks
    private List<Seen> split(List<HuskyBallCounter.Box> boxes) {
        List<HuskyBallCounter.Box> in = new ArrayList<>();
        for (HuskyBallCounter.Box b : boxes) {
            if (THIN_FRACTION <= 0 || b.bottom() >= H - 1
                    || b.height >= THIN_FRACTION * HuskyBallCounter.ballHeightPxAt(b.cy())) {
                in.add(b);
            }
        }
        List<Seen> out = new ArrayList<>();
        for (HuskyBallCounter.Box box : HuskyBallCounter.mergeBlocks(in)) {
            int n = new HuskyBallCounter.Cluster(box).balls;
            if (n <= 0) {
                continue;
            }
            double bw = HuskyBallCounter.ballPxAt(box.cy());
            double step = n > 1 ? (box.width - bw) / (n - 1) : 0;
            for (int i = 0; i < n; i++) {
                double x = n == 1 ? box.cx() : box.left + bw / 2 + i * step;
                out.add(new Seen(x, box.cy(), box.bottom(), bw));
            }
        }
        return out;
    }

    // Nearest ball seen this picture within OCCLUDE_BALLS ball widths (only ones carrying hidden balls if asked)
    private Ball nearest(List<Ball> tracks, double x, double y, double w, double now, boolean carrying) {
        if (OCCLUDE_BALLS <= 0) {
            return null;
        }
        Ball best = null;
        double bd = OCCLUDE_BALLS;
        for (Ball k : tracks) {
            if (k.last != now || (carrying && k.hidden <= 0)) {
                continue;
            }
            double d = Math.hypot(k.x - x, k.y - y) / w;
            if (d <= bd) {
                best = k;
                bd = d;
            }
        }
        return best;
    }

    // Found gone LOST_TIME after it was last seen: it left when it was last seen
    private void ballLeftBottom(Ball b, double now, int intake) {
        if (intake < 0) {
            return;
        }
        if (intake > 0 || now - lastIntakeIn <= INTAKE_GRACE) {
            add(1);
        } else {
            waiting.add(new double[]{b.last, b.travel});
        }
    }

    private void ballCameBack() {
        if (!waiting.isEmpty()) {
            waiting.remove(waiting.size() - 1);
        } else if (count > 0) {
            count--;
            takenBack++;
        }
    }

    private void add(int n) {
        count += n;
        countedIn += n;
    }

    // Balls in, after any taken back
    public int getCount() {
        return count;
    }

    public int getCountedIn() {
        return countedIn;
    }

    public int getTakenBack() {
        return takenBack;
    }

    // Balls that left through the bottom with the intake off, not counted yet
    public int getWaiting() {
        return waiting.size();
    }

    public int getBallsInView() {
        return balls.size();
    }
}
