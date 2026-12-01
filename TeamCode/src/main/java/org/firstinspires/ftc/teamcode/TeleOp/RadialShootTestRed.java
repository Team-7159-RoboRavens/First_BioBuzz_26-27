package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Drives toward and away from the HIVE (WorkingBotButtonMap.RADIAL_) while shooting, see StrafeShootTest. Start in the Red corner by the park spot with 4 balls
@TeleOp(name = "RadialShootTestRed", group = "Tuning")
public class RadialShootTestRed extends StrafeShootTest {
    @Override
    protected boolean isRed() { return true; }

    @Override
    protected boolean radial() { return true; }

    @Override
    protected String testName() { return "toward / away"; }
}
