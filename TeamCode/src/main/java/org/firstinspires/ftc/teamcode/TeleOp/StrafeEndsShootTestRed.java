package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Strafes and only feeds within END_ZONE of the ends (slowing down, turning around, speeding up), see StrafeShootTest. Start in the Red corner by the park spot with 4 balls
@TeleOp(name = "StrafeEndsShootTestRed", group = "Tuning")
public class StrafeEndsShootTestRed extends StrafeShootTest {
    @Override
    protected boolean isRed() { return true; }

    @Override
    protected FeedZone feedZone() { return FeedZone.NEAR_ENDS; }

    @Override
    protected String testName() { return "strafe ends"; }
}
