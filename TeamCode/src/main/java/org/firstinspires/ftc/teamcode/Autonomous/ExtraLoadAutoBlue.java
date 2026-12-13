package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// Three cycle plus an extra pickup from the park wall flower, then back to the first shoot pose to shoot again if our
// CELL is seen up (moving = waits there, not up in 0.5 s = around the HIVE to pre-shoot pose 2), then parks right, poses are in ThreeCycleBlueBase
@Autonomous(name = "ExtraLoadAutoBlue")
public class ExtraLoadAutoBlue extends ThreeCycleBlueBase {
    private final Pose parkPose = new Pose(130.9674, 50.5607, Math.toRadians(180));

    @Override protected Pose getParkPose() { return parkPose; }

    @Override
    protected PathState afterThirdVolley() {
        return PathState.EXTRA_APPROACH;
    }

    @Override protected PathState afterExtraPickup() { return PathState.RETURN_TO_SHOOT1; }
    @Override protected boolean crossIfNotUp() { return true; }
    @Override protected boolean faceTravelOnReturn() { return true; }
}
