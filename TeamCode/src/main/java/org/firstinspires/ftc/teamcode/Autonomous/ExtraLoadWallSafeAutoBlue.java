package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// ExtraLoadWall, but after the wall pickup waits 0.6 s at the wall, then straight back to pre-shoot pose 2 (the volley 3
// spot). Our CELL seen up there = shoots, then the extra flower if there is time, then parks. Tipped (moving or not
// seen up in 0.5 s) = parks without the extra flower
@Autonomous(name = "ExtraLoadWallSafeAutoBlue")
public class ExtraLoadWallSafeAutoBlue extends ExtraLoadWallAutoBlue {
    @Override protected double getWallWaitTime() { return 0.6; }
    // No CELL watch at the wall, always back to pre-shoot pose 2
    @Override protected double getWallTipWaitTime() { return 0; }
    @Override protected boolean wallGardenFirst() { return false; }
    @Override protected boolean wallShotCrosses() { return false; }
    // Parks from the extra flower, no going back to shoot
    @Override protected PathState afterExtraPickup() { return PathState.SHOOT_POS2_PARK_POS; }
}
