package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// ExtraLoadWallAutoBlue rotated 180 deg about (72, 72), see there
@Autonomous(name = "ExtraLoadWallAutoRed")
public class ExtraLoadWallAutoRed extends ExtraLoadAutoRed {
    private final Pose wallPose = new Pose(INTAKE_POSE.x(), getParkPose().y(), Math.toRadians(180));

    @Override protected Pose getWallPose() { return wallPose; }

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
        return shot != PathState.SHOOT_RETURN && super.waitForUpBefore(shot);
    }
}
