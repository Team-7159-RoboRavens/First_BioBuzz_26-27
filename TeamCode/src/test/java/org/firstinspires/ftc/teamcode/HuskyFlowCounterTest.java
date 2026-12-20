package org.firstinspires.ftc.teamcode;

import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.Assert.assertEquals;

// Fake pictures: real-size balls on the floor seen through HuskyBallCounter's camera model.
// Distances are inches ahead of the lens (smaller = closer = lower in the image, under 2.7 = out the bottom)
public class HuskyFlowCounterTest {
    private static final double DT = 0.03;
    private static final double D = 2.8;
    private HuskyFlowCounter counter;
    private double t;
    private int intake = 1;
    private double speed = 0;

    @Before
    public void setUp() {
        HuskyBallCounter.ROOF_HEIGHT = 7.42 + 2 / 25.4;
        HuskyBallCounter.TILT_DEG = 55;
        HuskyBallCounter.LENS_ABOVE_ROOF = 177.8 / 25.4;
        HuskyBallCounter.HFOV_DEG = 60;
        HuskyBallCounter.BALL_IDS = new int[]{};
        HuskyBallCounter.MAX_ROWS = 1;
        counter = new HuskyFlowCounter();
        t = 0;
        intake = 1;
        speed = 0;
    }

    private static HuskyBallCounter.Box ball(double ahead, double right) {
        return HuskyBallCounter.ballBox(ahead, right);
    }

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

    private void frame(HuskyBallCounter.Box... boxes) {
        List<HuskyBallCounter.Box> list = new ArrayList<>();
        for (HuskyBallCounter.Box b : boxes) {
            // Cut off at the image edge like the camera does
            int l = Math.max(0, b.left), tp = Math.max(0, b.top);
            int r = Math.min(HuskyBallCounter.IMAGE_WIDTH, b.right());
            int bt = Math.min(HuskyBallCounter.IMAGE_HEIGHT, b.bottom());
            if (r > l && bt > tp) {
                list.add(new HuskyBallCounter.Box(b.id, l, tp, r - l, bt - tp));
            }
        }
        counter.update(list, t, intake, speed);
        t += DT;
    }

    private void empty(int frames) {
        for (int i = 0; i < frames; i++) {
            frame();
        }
    }

    // One ball from far out to under the roller
    private void rollIn(double right) {
        for (double a = 22; a > 1; a -= 0.5) {
            frame(ball(a, right));
        }
    }

    @Test
    public void oneBallGoingInCountsOnce() {
        rollIn(0);
        empty(30);
        assertEquals(1, counter.getCount());
    }

    @Test
    public void fiveBallsOneAfterAnotherCountFive() {
        // No top: a 5th ball has to show
        for (int i = 0; i < 5; i++) {
            rollIn(0);
            empty(20);
        }
        assertEquals(5, counter.getCount());
    }

    @Test
    public void twoSideBySideCountTwo() {
        for (double a = 22; a > 1; a -= 0.5) {
            frame(blob(ball(a, -D / 2), ball(a, D / 2)));
        }
        empty(30);
        assertEquals(2, counter.getCount());
    }

    @Test
    public void ballThatStopsInFrontAndIsLeftBehindDoesNotCount() {
        // Rolls to 8 in ahead and stays, then the robot backs away: it goes back up and out the top
        for (double a = 22; a > 8; a -= 0.5) {
            frame(ball(a, 0));
        }
        for (int i = 0; i < 30; i++) {
            frame(ball(8, 0));
        }
        for (double a = 8; a < 30; a += 0.5) {
            frame(ball(a, 0));
        }
        empty(30);
        assertEquals(0, counter.getCount());
    }

    @Test
    public void ballThatComesBackOutTakesOneOff() {
        rollIn(0);
        empty(5);
        // Bounced off the roller: comes up out of the bottom and rolls away
        for (double a = 2.5; a < 20; a += 0.5) {
            frame(ball(a, 0));
        }
        empty(30);
        assertEquals(0, counter.getCount());
    }

    @Test
    public void ballDrivenOverWithIntakeOffWaitsThenCountsWhenIntakeRuns() {
        intake = 0;
        rollIn(0);
        // Known gone LOST_TIME after it was last seen
        empty(20);
        assertEquals(0, counter.getCount());
        assertEquals(1, counter.getWaiting());
        intake = 1;
        empty(20);
        assertEquals(1, counter.getCount());
        assertEquals(0, counter.getWaiting());
    }

    @Test
    public void waitingBallIsForgottenOnceTheRobotDrivesAway() {
        intake = 0;
        rollIn(0);
        // Robot keeps going at 30 in/s: well past the ball before the intake comes on
        speed = 30;
        empty(20);
        speed = 0;
        intake = 1;
        empty(20);
        assertEquals(0, counter.getCount());
    }

    @Test
    public void nothingCountsWhileOuttaking() {
        intake = -1;
        rollIn(0);
        empty(30);
        assertEquals(0, counter.getCount());
    }

    @Test
    public void fastBallWithRepeatedPicturesCountsOnce() {
        // HuskyLens repeats each picture for 3 loops, ball moves 1.5 in per picture
        for (double a = 22; a > 1; a -= 1.5) {
            HuskyBallCounter.Box b = ball(a, 0);
            frame(b);
            frame(b);
            frame(b);
        }
        empty(30);
        assertEquals(1, counter.getCount());
    }

    @Test
    public void ballFirstSeenAtTheBottomAndLostThereDoesNotCount() {
        // A flicker at the bottom edge, no ball came from in front
        for (int i = 0; i < 4; i++) {
            frame(ball(3.2, 0));
        }
        empty(30);
        assertEquals(0, counter.getCount());
    }
}
