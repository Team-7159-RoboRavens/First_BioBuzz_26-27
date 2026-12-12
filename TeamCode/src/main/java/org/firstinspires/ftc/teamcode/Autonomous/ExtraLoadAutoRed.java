package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// Three cycle plus an extra pickup from the park wall flower before parking right, poses are in ThreeCycleRedBase
@Autonomous(name = "ExtraLoadAutoRed")
public class ExtraLoadAutoRed extends ThreeCycleRedBase {
    private final Pose parkPose = new Pose(13.0326, 93.4393, Math.toRadians(0));

    // Shoot pose 2 (the volley 3 flower pickup) 0.1 in closer to the wall than the other Red autos (2026-12-11 driver).
    // The 12-11 runs stopped at y 126.85-127.03 with no timeout
    private final Pose shootPose2 = new Pose(SHOOT_POSE_2.x(), SHOOT_POSE_2.y() + 0.1, SHOOT_POSE_2.heading());

    @Override protected Pose getParkPose() { return parkPose; }
    @Override protected Pose getShootPose2() { return shootPose2; }

    @Override
    protected PathState afterThirdVolley() {
        return PathState.EXTRA_APPROACH;
    }

    // Volley 3 shakes once when no ball has gone by EARLY_SHAKE_TIME
    @Override
    protected boolean earlyShake() {
        return true;
    }

    // Stays at the extra flower 2.5 s longer than the other autos (3.0 s; 2026-12-10 2.0 s, 2026-12-11 driver: more).
    // The 12-11 runs parked with 5-6 s left, the park deadline still cuts it short when late
    @Override
    protected double getExtraPickupTime() {
        return EXTRA_PICKUP_TIME + 2.5;
    }
}
