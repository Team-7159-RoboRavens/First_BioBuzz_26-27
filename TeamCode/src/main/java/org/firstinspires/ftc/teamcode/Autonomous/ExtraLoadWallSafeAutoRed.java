package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// ExtraLoadWallSafeAutoBlue rotated 180 deg about (72, 72), see there
@Autonomous(name = "ExtraLoadWallSafeAutoRed")
public class ExtraLoadWallSafeAutoRed extends ExtraLoadWallAutoRed {
    @Override protected double getWallWaitTime() { return 0.6; }
    // No CELL watch at the wall, always back to pre-shoot pose 2
    @Override protected double getWallTipWaitTime() { return 0; }
    @Override protected boolean wallGardenFirst() { return false; }
    @Override protected boolean wallShotCrosses() { return false; }
    // Parks from the extra flower, no going back to shoot
    @Override protected PathState afterExtraPickup() { return PathState.SHOOT_POS2_PARK_POS; }
}
