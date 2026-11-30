package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Start in the Blue corner by the park spot with 4 balls, see StrafeShootTest
@TeleOp(name = "StrafeShootTestBlue", group = "Tuning")
public class StrafeShootTestBlue extends StrafeShootTest {
    @Override
    protected boolean isRed() { return false; }
}
