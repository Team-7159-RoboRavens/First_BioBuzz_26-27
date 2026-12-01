package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// TeleOpWorkingBotRed for matches: no teleop_log.csv and only the telemetry a driver needs
@TeleOp(name = "TeleOpMatchRed")
public class TeleOpMatchRed extends TeleOpWorkingBot {
    @Override
    protected boolean isRed() { return true; }

    @Override
    protected boolean isMatch() { return true; }
}
