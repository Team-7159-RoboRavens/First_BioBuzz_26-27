package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

// Swings the positional servo "servo" between its two ends (0 and 1) every 2 seconds while a bumper is held.
// g1: RB = start at 1, LB = start at 0, neither (or both) = hold where it is
@TeleOp(name = "PositionalServo", group = "Tuning")
public class PositionalServo extends LinearOpMode {
    static final double SWITCH_SECONDS = 2.0;

    @Override
    public void runOpMode() {
        Servo servo = hardwareMap.get(Servo.class, "servo");
        ElapsedTime timer = new ElapsedTime();
        boolean wasRunning = false;
        double position = 0;

        waitForStart();

        while (opModeIsActive()) {
            boolean rb = gamepad1.right_bumper;
            boolean lb = gamepad1.left_bumper;
            boolean running = rb != lb;

            if (running && !wasRunning) {
                // bumper just pressed: go to its end right away
                position = rb ? 1.0 : 0.0;
                servo.setPosition(position);
                timer.reset();
            } else if (running && timer.seconds() >= SWITCH_SECONDS) {
                position = position == 1.0 ? 0.0 : 1.0;
                servo.setPosition(position);
                timer.reset();
            }
            wasRunning = running;

            telemetry.addData("Running", running);
            telemetry.addData("Servo position", position);
            telemetry.addData("Next switch in", running ? String.format("%.1f s", SWITCH_SECONDS - timer.seconds()) : "-");
            telemetry.update();
        }
    }
}
