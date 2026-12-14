package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// From the three cycle start to the corner picked at init, see CornerParkBase
@Autonomous(name = "CornerParkBlue")
public class CornerParkBlue extends CornerParkBase {
    @Override protected Pose getStartPose() { return ThreeCycleBlueBase.SHOOT_POSE_1; }
    @Override protected boolean isRed() { return false; }
    @Override protected boolean isBackSide() { return false; }
}
