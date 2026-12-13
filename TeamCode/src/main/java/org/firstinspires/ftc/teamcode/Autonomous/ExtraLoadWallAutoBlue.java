package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// ExtraLoad, but after volley 3 drives intake first to the park wall in line with the park pose (x of the garden
// intake pose), up the park wall side to the first shoot pose, shoots there once our CELL is seen up (not up in 0.5 s
// = around the HIVE to pre-shoot pose 2 and shoots there), then the extra flower if there is time,
// back to the first shoot pose and shoots without the Limelight check if there is time, then parks right
@Autonomous(name = "ExtraLoadWallAutoBlue")
public class ExtraLoadWallAutoBlue extends ExtraLoadAutoBlue {
    private final Pose wallPose = new Pose(INTAKE_POSE.x(), getParkPose().y(), Math.toRadians(0));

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
