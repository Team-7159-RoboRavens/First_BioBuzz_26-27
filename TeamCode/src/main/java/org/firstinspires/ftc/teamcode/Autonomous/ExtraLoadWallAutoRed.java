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
}
