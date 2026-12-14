package org.firstinspires.ftc.teamcode.TeleOp;

import org.firstinspires.ftc.teamcode.ButtonMaps.CaydenButtonMap;
import org.firstinspires.ftc.teamcode.ButtonMaps.WorkingBotButtonMap;

// TeleOpWorkingBot plus g1 dpad drives to the flowers and shoot spots and wall braking (CaydenButtonMap).
// CaydenTeleOpBlue / CaydenTeleOpRed pick the alliance
public abstract class CaydenTeleOp extends TeleOpWorkingBot {
    @Override
    protected WorkingBotButtonMap createButtonMap() {
        return new CaydenButtonMap(this, robot, isRed());
    }
}
