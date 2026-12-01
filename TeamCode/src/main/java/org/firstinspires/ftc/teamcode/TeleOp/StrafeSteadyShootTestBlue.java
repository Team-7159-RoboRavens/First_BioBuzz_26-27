package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Strafes and only feeds more than END_ZONE from the ends (steady speed), see StrafeShootTest. Start in the Blue corner by the park spot with 4 balls
@TeleOp(name = "StrafeSteadyShootTestBlue", group = "Tuning")
public class StrafeSteadyShootTestBlue extends StrafeShootTest {
    @Override
    protected boolean isRed() { return false; }

    @Override
    protected FeedZone feedZone() { return FeedZone.AWAY_FROM_ENDS; }

    @Override
    protected String testName() { return "strafe steady"; }
}
