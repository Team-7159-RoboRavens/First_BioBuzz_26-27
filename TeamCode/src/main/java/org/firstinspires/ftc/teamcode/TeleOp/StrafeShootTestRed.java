package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Start in the Red corner by the park spot with 4 balls, see StrafeShootTest
@TeleOp(name = "StrafeShootTestRed", group = "Tuning")
public class StrafeShootTestRed extends StrafeShootTest {
    @Override
    protected boolean isRed() { return true; }
}
