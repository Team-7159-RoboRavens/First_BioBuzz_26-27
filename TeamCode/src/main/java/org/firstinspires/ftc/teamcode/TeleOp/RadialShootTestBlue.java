package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Drives toward and away from the HIVE (WorkingBotButtonMap.RADIAL_) while shooting, see StrafeShootTest. Start in the Blue corner by the park spot with 4 balls
@TeleOp(name = "RadialShootTestBlue", group = "Tuning")
public class RadialShootTestBlue extends StrafeShootTest {
    @Override
    protected boolean isRed() { return false; }

    @Override
    protected boolean radial() { return true; }

    @Override
    protected String testName() { return "toward / away"; }
}
