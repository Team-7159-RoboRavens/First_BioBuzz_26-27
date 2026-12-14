package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// From the BackSide start to the corner picked at init, see CornerParkBase
@Autonomous(name = "CornerParkBackSideRed")
public class CornerParkBackSideRed extends CornerParkBase {
    @Override protected Pose getStartPose() { return BackSideRedBase.BACK_START_POSE; }
    @Override protected boolean isRed() { return true; }
    @Override protected boolean isBackSide() { return true; }
}
