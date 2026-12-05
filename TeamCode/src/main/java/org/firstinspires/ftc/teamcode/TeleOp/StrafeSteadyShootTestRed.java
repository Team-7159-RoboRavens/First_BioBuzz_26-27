package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Strafes and only feeds more than END_ZONE from the ends (steady speed), see StrafeShootTest. Start in the Red corner by the park spot with 4 balls
@TeleOp(name = "StrafeSteadyShootTestRed", group = "Tuning")
public class StrafeSteadyShootTestRed extends StrafeShootTest {
    @Override
    protected boolean isRed() { return true; }

    @Override
    protected FeedZone feedZone() { return FeedZone.AWAY_FROM_ENDS; }

    @Override
    protected String testName() { return "strafe steady"; }
}
