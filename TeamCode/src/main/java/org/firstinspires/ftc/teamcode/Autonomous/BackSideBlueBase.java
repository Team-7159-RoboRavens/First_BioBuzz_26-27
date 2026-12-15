package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Shooter.SweepShotConfig;

// Starts on the other side of our HIVE from the three cycle, where our CELL starts down. Waits for the HIVE to tip,
// shoots, picks up the flower next to it and shoots at the volley 2 spot like three cycle volley 3, then parks
public abstract class BackSideBlueBase extends ThreeCycleBlueBase {
    // Three cycle start flipped across y = 72 and 0.9 in off the wall (0.3 + 0.6, 2026-12-12), center on the park side
    // That side is 1.5 in to the shooter's left of x = 72, past it (2026-12-12)
    protected static final Pose BACK_START_POSE = new Pose(72 + SimpleParkBase.ROBOT_WIDTH / 2 - 1.5,
            144 - SHOOT_POSE_1.y() + 0.9, Math.toRadians(-90));
    // 3 in toward the HIVE like the three cycle MOVE, turned so the shooter faces our CELL (teleop aim math)
    // Worked out with the older shot settings (SweepShotConfig default), whatever op mode ran before
    protected static final Pose BACK_SHOT_POSE = SweepShotConfig.withDefault(
            () -> aimedPose(BACK_START_POSE.x(), BACK_START_POSE.y() + 3, false));
    protected static final double BACK_SHOT_RPM = SweepShotConfig.withDefault(() -> aimedRPM(BACK_SHOT_POSE, false));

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
