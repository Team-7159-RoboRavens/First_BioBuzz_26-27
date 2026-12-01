package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Strafes at the speed and line distance picked with g2 dpad during init, see StrafeShootTest. Start in the Red corner by the park spot with 4 balls
@TeleOp(name = "StrafeSpeedShootTestRed", group = "Tuning")
public class StrafeSpeedShootTestRed extends StrafeShootTest {
    @Override
    protected boolean isRed() { return true; }

    @Override
    protected boolean chooseSpeed() { return true; }

    @Override
    protected String testName() { return "strafe speed"; }
}
