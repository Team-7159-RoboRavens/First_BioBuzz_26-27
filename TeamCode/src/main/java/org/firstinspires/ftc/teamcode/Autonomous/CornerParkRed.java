package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// From the three cycle start to the corner picked at init, see CornerParkBase
@Autonomous(name = "CornerParkRed")
public class CornerParkRed extends CornerParkBase {
    @Override protected Pose getStartPose() { return ThreeCycleRedBase.SHOOT_POSE_1; }
    @Override protected boolean isRed() { return true; }
    @Override protected boolean isBackSide() { return false; }
}
