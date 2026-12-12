package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// Three cycle plus an extra pickup from the park wall flower before parking right, poses are in ThreeCycleBlueBase
@Autonomous(name = "ExtraLoadAutoBlue")
public class ExtraLoadAutoBlue extends ThreeCycleBlueBase {
    private final Pose parkPose = new Pose(130.9674, 50.5607, Math.toRadians(180));

    @Override protected Pose getParkPose() { return parkPose; }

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
