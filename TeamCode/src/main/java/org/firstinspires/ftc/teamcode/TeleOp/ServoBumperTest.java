package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

// Spins the continuous rotation servo "servo" at full power.
// g1: RB = forward, LB = reverse, neither (or both) = stop
@TeleOp(name = "ServoBumperTest", group = "Tuning")
public class ServoBumperTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        CRServo servo = hardwareMap.get(CRServo.class, "servo");

        waitForStart();

        while (opModeIsActive()) {
            double power = 0;
            if (gamepad1.right_bumper && !gamepad1.left_bumper) power = 1.0;
            else if (gamepad1.left_bumper && !gamepad1.right_bumper) power = -1.0;
            servo.setPower(power);

            telemetry.addData("Servo power", power);
            telemetry.update();
        }
        servo.setPower(0);
    }
}
