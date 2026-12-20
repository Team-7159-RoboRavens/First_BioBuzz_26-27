package org.firstinspires.ftc.teamcode;

import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.Assert.assertEquals;

// Fake frames: real-size balls rolling toward the robot on the floor, seen through the camera model.
// Distances are inches ahead of the lens (smaller = closer = lower in the image)
public class HuskyBallCounterTest {
    private static final double DT = 0.03;
    // Ball diameter, inches
    private static final double D = 2.8;
    private HuskyBallCounter counter;
    private double t;

    @Before
    public void setUp() {
        HuskyBallCounter.FLOW_DOWN = true;
        HuskyBallCounter.COUNT_LINE_Y = 160;
        HuskyBallCounter.ROOF_HEIGHT = 7.42 + 2 / 25.4;
        HuskyBallCounter.TILT_DEG = 55;
        HuskyBallCounter.LENS_ABOVE_ROOF = 177.8 / 25.4;
        HuskyBallCounter.HFOV_DEG = 60;
        HuskyBallCounter.BALL_IDS = new int[]{};
        HuskyBallCounter.MAX_ROWS = 1;
        counter = new HuskyBallCounter();
        t = 0;
    }

    private static HuskyBallCounter.Box ball(double ahead, double right) {
        return HuskyBallCounter.ballBox(ahead, right);
    }

    // One block around all these balls, the way touching balls come out
    private static HuskyBallCounter.Box blob(HuskyBallCounter.Box... balls) {
        int l = Integer.MAX_VALUE, tp = Integer.MAX_VALUE, r = Integer.MIN_VALUE, b = Integer.MIN_VALUE;
        for (HuskyBallCounter.Box x : balls) {
            l = Math.min(l, x.left);
            tp = Math.min(tp, x.top);
            r = Math.max(r, x.right());
            b = Math.max(b, x.bottom());
        }
        return new HuskyBallCounter.Box(1, l, tp, r - l, b - tp);
    }

    private boolean reversing = false;

    private void frame(HuskyBallCounter.Box... boxes) {
        List<HuskyBallCounter.Box> list = new ArrayList<>();
        for (HuskyBallCounter.Box b : boxes) {
            // Cut off at the image edge like the camera does
            int l = Math.max(0, b.left), tp = Math.max(0, b.top);
            int r = Math.min(HuskyBallCounter.IMAGE_WIDTH, b.right()), bt = Math.min(HuskyBallCounter.IMAGE_HEIGHT, b.bottom());
            if (r > l && bt > tp) {
                list.add(new HuskyBallCounter.Box(b.id, l, tp, r - l, bt - tp));
            }
        }
        counter.update(list, t, reversing);
        t += DT;
    }

    private void empty() {
        for (int i = 0; i < 20; i++) {
            frame();
        }
    }

    @Test
    public void oneBallCountsOnce() {
        for (double a = 30; a > 1; a -= 0.5) {
            frame(ball(a, 0));
        }
        empty();
        assertEquals(1, counter.getCount());
    }

    @Test
    public void twoSideBySideInOneBlock() {
        for (double a = 30; a > 1; a -= 0.5) {
            frame(blob(ball(a, -D / 2), ball(a, D / 2)));
        }
        empty();
        assertEquals(2, counter.getCount());
    }

    @Test
    public void threeSideBySideInOneBlock() {
        for (double a = 30; a > 1; a -= 0.5) {
            frame(blob(ball(a, -D), ball(a, 0), ball(a, D)));
        }
        empty();
        assertEquals(3, counter.getCount());
    }

    @Test
    public void twoInARowThatSplitApart() {
        // Touching one behind the other (one block), then the front one speeds away
        double front = 30, back = 30 + D;
        for (int i = 0; i < 80; i++) {
            if (back - front < D + 0.3) {
                frame(blob(ball(front, 0), ball(back, 0)));
            } else {
                frame(ball(front, 0), ball(back, 0));
            }
            front -= i < 30 ? 0.5 : 0.9;
            back -= 0.5;
        }
        empty();
        assertEquals(2, counter.getCount());
    }

    @Test
    public void twoInARowStayTogether() {
        // Row guessing (off on the robot since 2026-12-18) still works when turned on
        HuskyBallCounter.MAX_ROWS = 3;
        for (double a = 30; a > 1; a -= 0.5) {
            frame(blob(ball(a, 0), ball(a + D, 0)));
        }
        empty();
        assertEquals(2, counter.getCount());
    }

    @Test
    public void ballWithHolesSplitIntoBlocks() {
        for (double a = 30; a > 1; a -= 0.5) {
            HuskyBallCounter.Box b = ball(a, 0);
            int hw = b.width / 2, hh = b.height / 2, g = Math.max(1, b.width / 12);
            // Four pieces of one ball with small gaps between
            frame(new HuskyBallCounter.Box(1, b.left, b.top, hw - g, hh - g),
                    new HuskyBallCounter.Box(1, b.left + hw + g, b.top, b.width - hw - g, hh - g),
                    new HuskyBallCounter.Box(1, b.left, b.top + hh + g, hw - g, b.height - hh - g),
                    new HuskyBallCounter.Box(1, b.left + hw + g, b.top + hh + g, b.width - hw - g, b.height - hh - g));
        }
        empty();
        assertEquals(1, counter.getCount());
    }

    @Test
    public void fourBallsTwoByTwo() {
        // Two pairs side by side, the back pair touching the front pair, then they separate
        double front = 30, back = 30 + D;
        for (int i = 0; i < 80; i++) {
            HuskyBallCounter.Box f = blob(ball(front, -D / 2), ball(front, D / 2));
            HuskyBallCounter.Box b = blob(ball(back, -D / 2), ball(back, D / 2));
            if (back - front < D + 0.3) {
                frame(blob(f, b));
            } else {
                frame(f, b);
            }
            front -= i < 30 ? 0.5 : 0.9;
            back -= 0.5;
        }
        empty();
        assertEquals(4, counter.getCount());
    }

    @Test
    public void ballSpitBackOutComesOff() {
        double lineAhead = HuskyBallCounter.floorDistanceAt(HuskyBallCounter.COUNT_LINE_Y);
        double a = 30;
        for (; a > lineAhead - 2; a -= 0.5) {
            frame(ball(a, 0));
        }
        assertEquals(1, counter.getCount());
        for (; a < 30; a += 0.5) {
            frame(ball(a, 0));
        }
        assertEquals(0, counter.getCount());
    }

    @Test
    public void outtakeTakesOffBallsFromUnderTheRoller() {
        // 4 balls went in and out of view, then the outtake pushes them back out one at a time
        double lineAhead = HuskyBallCounter.floorDistanceAt(HuskyBallCounter.COUNT_LINE_Y);
        for (int n = 0; n < 4; n++) {
            for (double a = 30; a > 2; a -= 0.5) {
                frame(ball(a, 0));
            }
            empty();
        }
        assertEquals(4, counter.getCount());
        reversing = true;
        for (int n = 0; n < 2; n++) {
            for (double a = lineAhead - 6; a < 30; a += 0.5) {
                frame(ball(a, 0));
            }
            empty();
        }
        assertEquals(2, counter.getCount());
        // Two side by side come out together
        for (double a = lineAhead - 6; a < 30; a += 0.5) {
            frame(blob(ball(a, -D / 2), ball(a, D / 2)));
        }
        empty();
        assertEquals(0, counter.getCount());
        assertEquals(4, counter.getTakenBack());
    }

    @Test
    public void backBallFallsBehindLineAfterSplitKeepsCount() {
        // Row guessing (off on the robot since 2026-12-18) still works when turned on
        HuskyBallCounter.MAX_ROWS = 3;
        // Two in a row come in together and count, then they come apart and the back one rolls back behind the line
        double lineAhead = HuskyBallCounter.floorDistanceAt(HuskyBallCounter.COUNT_LINE_Y);
        double front = 30;
        for (; front > lineAhead - 2; front -= 0.5) {
            frame(blob(ball(front, 0), ball(front + D, 0)));
        }
        assertEquals(2, counter.getCount());
        double back = front + D;
        for (int i = 0; i < 40; i++) {
            if (back - front < D + 0.3) {
                frame(blob(ball(front, 0), ball(back, 0)));
            } else {
                frame(ball(front, 0), ball(back, 0));
            }
            front -= 0.5;
            back = Math.min(back + 0.1, lineAhead + 2);
        }
        empty();
        assertEquals(2, counter.getCount());
    }

    @Test
    public void gappedPairInARowCountsTwo() {
        // A gap of most of a ball makes one box (the front ball hides the floor behind it). Seen as one ball while
        // together, it's two once the gap shows: the split adds the hidden one, never more
        // Needs the 45 deg bracket: at 60 deg a gap that big shows
        HuskyBallCounter.TILT_DEG = 45;
        HuskyBallCounter.LENS_ABOVE_ROOF = 42.0 / 25.4;
        HuskyBallCounter.COUNT_LINE_Y = 130;
        double lineAhead = HuskyBallCounter.floorDistanceAt(HuskyBallCounter.COUNT_LINE_Y);
        double front = 30, back = front + 1.85 * D;
        int most = 0;
        while (back > 1) {
            HuskyBallCounter.Box f = ball(front, 0), b = ball(back, 0);
            boolean together = front > lineAhead - 1.5;
            if (together) {
                frame(blob(f, b));
            } else {
                frame(f, b);
            }
            most = Math.max(most, counter.getCount());
            front -= together ? 0.6 : 0.9;
            back -= 0.6;
        }
        empty();
        assertEquals(2, most);
        assertEquals(2, counter.getCount());
    }

    @Test
    public void spatOutBallRollingBackInDoesNotCount() {
        // First seen already past the line (thrown out from under the roller, 2026-12-18 trial 9): not a new ball
        double lineAhead = HuskyBallCounter.floorDistanceAt(HuskyBallCounter.COUNT_LINE_Y);
        for (double a = lineAhead - 2; a > 1; a -= 0.5) {
            frame(ball(a, 0));
        }
        empty();
        assertEquals(0, counter.getCount());
    }

    @Test
    public void ballLeavingThroughTheBottomIsNotTakenBack() {
        // Two balls side by side with a gap (two blocks, one group of tracks), the left one a bit ahead. It leaves
        // through the bottom of the image first: the one still in view mustn't take it back off (2026-12-18 test)
        for (double a = 30; a > -4; a -= 0.5) {
            frame(ball(a, -0.7 * D), ball(a + 1.5, 0.7 * D));
        }
        empty();
        assertEquals(2, counter.getCount());
        assertEquals(0, counter.getTakenBack());
    }
}
