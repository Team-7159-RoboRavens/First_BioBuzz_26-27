package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// ExtraLoad, but after volley 3 drives intake first to the park wall (x of the garden intake pose, side 0.4 in off the
// tile seam nearest the y = 0 wall) and watches our CELL there for up to 1 s. Tipping = up the park wall side to the
// first shoot pose, shoots there once up (not up in 0.5 s = around the HIVE to pre-shoot pose 2). Not tipped = back to
// pre-shoot pose 2, shoots once up (not up = around to the first shoot pose). Then the extra flower if there is time,
// back to the first shoot pose and shoots without the Limelight check if there is time, then parks right
@Autonomous(name = "ExtraLoadWallAutoBlue")
public class ExtraLoadWallAutoBlue extends ExtraLoadAutoBlue {
    private final Pose wallPose = new Pose(INTAKE_POSE.x(), WALL_LANE_Y, Math.toRadians(0));

    @Override protected Pose getWallPose() { return wallPose; }
    @Override protected double getWallTipWaitTime() { return 1.0; }

    @Override
    protected PathState afterThirdVolley() {
        return PathState.WALL_APPROACH;
    }

    // After the extra flower back to the first shoot pose (where GardenCycle shoots) if there is time, shoots there
    // without the Limelight check, then parks
    @Override protected boolean returnOnlyIfTime() { return true; }
    @Override protected boolean crossIfNotUp() { return false; }
    @Override
    protected boolean waitForUpBefore(PathState shot) {
        // Tip seen at the wall: no CELL check at the first shoot pose either
        boolean afterWallTip = shot == PathState.SHOOT_CROSS && crossedFromWall();
        return shot != PathState.SHOOT_RETURN && !afterWallTip && super.waitForUpBefore(shot);
    }
}
