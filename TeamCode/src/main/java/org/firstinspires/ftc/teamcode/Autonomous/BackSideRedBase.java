package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Shooter.SweepShotConfig;

// BackSideBlueBase rotated 180 deg about (72, 72), see there. The start y is 0.6 in off the wall (skips the Blue 0.3 in offset)
public abstract class BackSideRedBase extends ThreeCycleRedBase {
    protected static final Pose BACK_START_POSE = new Pose(
            144 - BackSideBlueBase.BACK_START_POSE.x(), 144 - SHOOT_POSE_1.y() - 0.6, Math.toRadians(90));
    // Worked out with the older shot settings (SweepShotConfig default), whatever op mode ran before
    protected static final Pose BACK_SHOT_POSE = SweepShotConfig.withDefault(
            () -> aimedPose(BACK_START_POSE.x(), BACK_START_POSE.y() - 3, true));
    protected static final double BACK_SHOT_RPM = SweepShotConfig.withDefault(() -> aimedRPM(BACK_SHOT_POSE, true));

    @Override protected Pose getStartPose() { return BACK_START_POSE; }
    @Override protected Pose getFirstShotPose() { return BACK_SHOT_POSE; }
    @Override protected double getFirstShotRPM() { return BACK_SHOT_RPM; }
    @Override protected PathState getFirstState() { return PathState.WAIT_FOR_TIP; }
    @Override protected PathState afterFirstVolley() { return PathState.BACK_TO_LOWER; }
    // 0.8 s longer than the three cycle at the volley 3 flower (2026-12-13)
    @Override protected double getFlower3PickupTime() { return EXTRA_FLOWER_TIME + 0.8; }

    // Both volleys wait for our CELL on this side to be up
    @Override
    protected boolean waitForUpBefore(PathState shot) {
        return shot == PathState.SHOOT_PRELOAD1 || shot == PathState.SHOOT_PRELOAD3 || super.waitForUpBefore(shot);
    }
}
