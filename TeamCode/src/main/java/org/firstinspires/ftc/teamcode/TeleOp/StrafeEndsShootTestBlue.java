package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Strafes and only feeds within END_ZONE of the ends (slowing down, turning around, speeding up), see StrafeShootTest. Start in the Blue corner by the park spot with 4 balls
@TeleOp(name = "StrafeEndsShootTestBlue", group = "Tuning")
public class StrafeEndsShootTestBlue extends StrafeShootTest {
    @Override
    protected boolean isRed() { return false; }

    @Override
    protected FeedZone feedZone() { return FeedZone.NEAR_ENDS; }

    @Override
    protected String testName() { return "strafe ends"; }
}
