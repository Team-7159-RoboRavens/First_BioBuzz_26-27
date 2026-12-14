package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Autonomous.CornerParkBase;
import org.firstinspires.ftc.teamcode.ButtonMaps.CaydenButtonMap;
import org.firstinspires.ftc.teamcode.ButtonMaps.WorkingBotButtonMap;
import org.firstinspires.ftc.teamcode.Localization.KalmanPositionFilter;

// Cayden teleop that starts by driving from the last saved auto pose (any age) to the corner picked at init
// (g1 / g2 dpad up / down) and pushing into it, like the CornerPark autos. Any g1 stick, trigger or right bumper
// takes over. CornerParkTeleOpBlue / CornerParkTeleOpRed pick the alliance
public abstract class CornerParkTeleOp extends CaydenTeleOp {
    private CornerParkBase.Corner corner;
    private boolean upLast, downLast;

    @Override
    protected WorkingBotButtonMap createButtonMap() {
        return new CaydenButtonMap(this, robot, isRed()) {
            // The most recent save, however old
            @Override
            protected double autoPoseMaxAge() {
                return Double.POSITIVE_INFINITY;
            }
        };
    }

    @Override
    public void init() {
        super.init();
        // Our own park corner unless changed
        corner = isRed() ? CornerParkBase.Corner.RED_PARK : CornerParkBase.Corner.BLUE_PARK;
    }

    @Override
    public void init_loop() {
        super.init_loop();
        boolean up = gamepad1.dpad_up || gamepad2.dpad_up;
        boolean down = gamepad1.dpad_down || gamepad2.dpad_down;
        CornerParkBase.Corner[] all = CornerParkBase.Corner.values();
        if (up && !upLast) {
            corner = all[(corner.ordinal() + all.length - 1) % all.length];
        }
        if (down && !downLast) {
            corner = all[(corner.ordinal() + 1) % all.length];
        }
        upLast = up;
        downLast = down;
        telemetry.addLine("dpad up / down to pick the corner");
        for (CornerParkBase.Corner c : all) {
            telemetry.addLine((c == corner ? ">> " : "   ") + c.label);
        }
    }

    @Override
    public void start() {
        super.start();
        ((CaydenButtonMap) bm).driveToCornerAtStart(corner);
    }

    @Override
    public void loop() {
        super.loop();
        telemetry.addData("corner", corner.label + (((CaydenButtonMap) bm).isCornerDone() ? " (there)" : ""));
        // Filtered pose minus the corner pose, the pose error once flat in the corner
        KalmanPositionFilter.FieldPosition p = bm.getLastPosition();
        if (p != null) {
            Pose end = corner.pose();
            telemetry.addData("corner error x / y / heading", "%.2f in / %.2f in / %.1f deg",
                    p.xInches - end.x(), p.yInches - end.y(),
                    Math.toDegrees(Math.IEEEremainder(p.headingRadians - end.heading(), 2 * Math.PI)));
        }
    }
}
