package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Strafes at the speed and line distance picked with g2 dpad during init, see StrafeShootTest. Start in the Blue corner by the park spot with 4 balls
@TeleOp(name = "StrafeSpeedShootTestBlue", group = "Tuning")
public class StrafeSpeedShootTestBlue extends StrafeShootTest {
    @Override
    protected boolean isRed() { return false; }

    @Override
    protected boolean chooseSpeed() { return true; }

    @Override
    protected String testName() { return "strafe speed"; }
}
