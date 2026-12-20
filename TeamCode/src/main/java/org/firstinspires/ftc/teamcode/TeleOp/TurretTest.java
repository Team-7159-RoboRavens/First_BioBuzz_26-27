package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

// ServoBumperTest + ShooterRpmTest in one, no Robot class
// g1 turret ("servo", CR): RB = forward, LB = reverse, neither (or both) = stop
// g1 shooter ("shooter"): dpad up +1000, dpad right +100, Y +10, B +1, A -20, dpad down = 0
@TeleOp(name = "TurretTest", group = "Tuning")
public class TurretTest extends LinearOpMode {
    // 28 for a bare goBILDA/REV motor, change if geared
    public static double TICKS_PER_REV = 28.0;

    @Override
    public void runOpMode() {
        CRServo turret = hardwareMap.get(CRServo.class, "servo");

        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        double targetRpm = 0;
        boolean lastUp = false, lastRight = false, lastDown = false;
        boolean lastY = false, lastB = false, lastA = false;

        telemetry.addLine("Ready");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // turret
            double turretPower = 0;
            if (gamepad1.right_bumper && !gamepad1.left_bumper) turretPower = 1.0;
            else if (gamepad1.left_bumper && !gamepad1.right_bumper) turretPower = -1.0;
            turret.setPower(turretPower);

            // shooter
            if (gamepad1.dpad_up && !lastUp) targetRpm += 1000;
            if (gamepad1.dpad_right && !lastRight) targetRpm += 100;
            if (gamepad1.y && !lastY) targetRpm += 10;
            if (gamepad1.b && !lastB) targetRpm += 1;
            if (gamepad1.a && !lastA) targetRpm = Math.max(0, targetRpm - 20);
            if (gamepad1.dpad_down && !lastDown) targetRpm = 0;

            lastUp = gamepad1.dpad_up;
            lastRight = gamepad1.dpad_right;
            lastY = gamepad1.y;
            lastB = gamepad1.b;
            lastA = gamepad1.a;
            lastDown = gamepad1.dpad_down;

            if (targetRpm == 0) {
                shooter.setPower(0);
            } else {
                shooter.setVelocity(targetRpm / 60.0 * TICKS_PER_REV);
            }

            double actualRpm = shooter.getVelocity() / TICKS_PER_REV * 60.0;
            telemetry.addData("Turret power", turretPower);
            telemetry.addData("Target RPM", "%.0f", targetRpm);
            telemetry.addData("Actual RPM", "%.0f", actualRpm);
            telemetry.addData("Shooter power", "%.2f", shooter.getPower());
            telemetry.update();
        }

        turret.setPower(0);
        shooter.setPower(0);
    }
}
