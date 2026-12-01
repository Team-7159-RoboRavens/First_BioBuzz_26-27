package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// TeleOpWorkingBotBlue for matches: no teleop_log.csv and only the telemetry a driver needs
@TeleOp(name = "TeleOpMatchBlue")
public class TeleOpMatchBlue extends TeleOpWorkingBot {
    @Override
    protected boolean isRed() { return false; }

    @Override
    protected boolean isMatch() { return true; }
}
