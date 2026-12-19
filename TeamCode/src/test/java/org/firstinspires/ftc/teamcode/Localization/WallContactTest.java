package org.firstinspires.ftc.teamcode.Localization;

import com.pedropathing.math.Pose;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class WallContactTest {
    @Test
    public void contactNeedsPowerStillnessAndTime() {
        WallContact c = new WallContact();
        // Pushed, not moving, near the wall: counts only after CONTACT_TIME, then again every REPEAT_SECONDS
        assertFalse(c.update(1, 0.2, 0, 0, 0.5, 10.0));
        assertFalse(c.update(1, 0.2, 0, 0, 0.5, 10.1));
        assertTrue(c.update(1, 0.2, 0, 0, 0.5, 10.2));
        assertTrue(c.isTouching(1));
        assertFalse(c.update(1, 0.2, 0, 0, 0.5, 10.5));
        assertTrue(c.update(1, 0.2, 0, 0, 0.5, 11.3));
        // Still moving toward it, too little power, or too far from where the wall should be: no contact
        WallContact d = new WallContact();
        for (double t = 0; t < 1; t += 0.05) {
            assertFalse(d.update(0, 0.2, 5, 0, 0.5, t));
            assertFalse(d.update(1, 0.05, 0, 0, 0.5, t));
            assertFalse(d.update(2, 0.2, 0, 0, 6, t));
            assertFalse(d.update(3, 0.2, 0, Math.toRadians(90), 0.5, t));
        }
    }

    @Test
    public void learningSplitsTheMissBetweenPoseAndWall() {
        WallContact.resetLearned();
        // Pose 2 in short of the wall, pose and wall equally unsure: about half each
        double poseVar = WallContact.WALL_SIGMA * WallContact.WALL_SIGMA;
        double variance = WallContact.learn(2, 2.0, poseVar);
        double flex = WallContact.FLEX_SIGMA * WallContact.FLEX_SIGMA;
        assertEquals(poseVar + flex, variance, 1e-9);
        double s = poseVar + poseVar + flex;
        assertEquals(-2.0 * poseVar / s, WallContact.getShift(2), 1e-9);
        assertTrue(WallContact.getShiftSigma(2) < WallContact.WALL_SIGMA);
        // Never learned past SHIFT_MAX
        for (int i = 0; i < 50; i++) {
            WallContact.learn(0, 20, 1e-6);
        }
        assertEquals(-WallContact.SHIFT_MAX, WallContact.getShift(0), 1e-9);
        WallContact.resetLearned();
        assertEquals(0, WallContact.getShift(0), 0);
    }

    @Test
    public void kalmanAxisCorrectionMovesOnlyThatAxis() {
        KalmanPositionFilter filter = new KalmanPositionFilter(new Pose(72, 72, 0));
        filter.update(0, 0, 0, 0.02);
        double before = filter.getAxisVariance(0);
        double r = filter.correctAxis(0, 74, 1e-6);
        KalmanPositionFilter.FieldPosition p = filter.getPosition();
        assertEquals(2, r, 1e-6);
        assertEquals(74, p.xInches, 1e-3);
        assertEquals(72, p.yInches, 1e-6);
        assertTrue(filter.getAxisVariance(0) < before);
        // An equally unsure measurement goes halfway
        KalmanPositionFilter f2 = new KalmanPositionFilter(new Pose(72, 72, 0));
        f2.update(0, 0, 0, 0.02);
        f2.correctAxis(1, 70, f2.getAxisVariance(1));
        assertEquals(71, f2.getPosition().yInches, 1e-6);
    }
}
