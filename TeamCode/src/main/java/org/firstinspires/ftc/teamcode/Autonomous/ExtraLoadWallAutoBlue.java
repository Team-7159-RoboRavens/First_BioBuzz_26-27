package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// ExtraLoad, but after volley 3 drives intake first to the park wall in line with the park pose (x of the garden
// intake pose), back to pre-shoot pose 2, shoots there if our CELL is seen up, then parks right
@Autonomous(name = "ExtraLoadWallAutoBlue")
public class ExtraLoadWallAutoBlue extends ExtraLoadAutoBlue {
    private final Pose wallPose = new Pose(INTAKE_POSE.x(), getParkPose().y(), Math.toRadians(0));

    @Override protected Pose getWallPose() { return wallPose; }

    @Override
    protected PathState afterThirdVolley() {
        return PathState.WALL_APPROACH;
    }
}
