package org.firstinspires.ftc.teamcode.ButtonMaps;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Robot;

// WorkingBotButtonMap plus CaydenButtonMap's auto park only (no dpad drives, wall braking or Cayden shot settings).
// The match and working bot teleops use it
public class ParkButtonMap extends CaydenButtonMap {
    public ParkButtonMap(OpMode op, Robot r, boolean red) {
        super(op, r, red);
    }

    @Override
    protected boolean caydenControls() {
        return false;
    }
}
