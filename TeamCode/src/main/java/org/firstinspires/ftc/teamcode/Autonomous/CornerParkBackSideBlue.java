package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// From the BackSide start to the corner picked at init, see CornerParkBase
@Autonomous(name = "CornerParkBackSideBlue")
public class CornerParkBackSideBlue extends CornerParkBase {
    @Override protected Pose getStartPose() { return BackSideBlueBase.BACK_START_POSE; }
    @Override protected boolean isRed() { return false; }
    @Override protected boolean isBackSide() { return true; }
}
