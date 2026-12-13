package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.Localization.HubTilt;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.ButtonMaps.Mechanumdrive;
import org.firstinspires.ftc.teamcode.Limelight.Limelight;
import org.firstinspires.ftc.teamcode.MotorPowers;
import org.firstinspires.ftc.teamcode.Robot;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

// Checks the robot before a match in about 15 s: battery, Pinpoint, Control Hub IMU, Limelight, each drive wheel,
// driving forward and turning (the pods have to agree), intake and flywheel. Then g1 x runs the transfer and g1 y
// moves the flower so they can be watched. The robot drives about 6 in forward and back and turns a little:
// give it room, and take the balls out (the transfer test can shoot them)
@TeleOp(name = "PreMatchCheck", group = "Check")
public class PreMatchCheck extends LinearOpMode {
    // ---------------- Tuning ----------------
    public static double BATTERY_GOOD_VOLTS = 12.8;
    public static double BATTERY_LOW_VOLTS = 12.2;
    // One wheel at a time: power, seconds, and the least speed that counts as turning, ticks/s
    public static double WHEEL_POWER = 0.25;
    public static double WHEEL_SECONDS = 0.4;
    public static double WHEEL_MIN_TICKS_PER_SECOND = 100;
    // Drive forward then back, and turn left then right: power, seconds each way, the least the pods must see
    public static double DRIVE_POWER = 0.3;
    public static double DRIVE_SECONDS = 0.4;
    public static double DRIVE_MIN_INCHES = 2;
    public static double TURN_POWER = 0.3;
    public static double TURN_SECONDS = 0.4;
    public static double TURN_MIN_DEG = 10;
    public static double INTAKE_POWER = 0.5;
    public static double INTAKE_SECONDS = 0.5;
    public static double INTAKE_MIN_TICKS_PER_SECOND = 200;
    // Flywheel spins to this RPM and must get within FLYWHEEL_TOLERANCE in FLYWHEEL_TIMEOUT seconds
    public static double FLYWHEEL_RPM = 190;
    public static double FLYWHEEL_TOLERANCE = 5;
    public static double FLYWHEEL_TIMEOUT = 4;
    public static double TRANSFER_SECONDS = 0.25;
    // ----------------------------------------

    private static final double MM_PER_INCH = 25.4;
    private static final String[] WHEEL_NAMES = {"left front", "right front", "left back", "right back"};

    private Robot robot;
    private List<LynxModule> hubs;
    private final List<String> results = new ArrayList<>();
    private int fails = 0, warns = 0;

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap, 10);
        hubs = robot.hubs;
        GoBildaPinpointDriver pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");
        HubTilt hubTilt = new HubTilt(hardwareMap);
        DcMotorEx intake = hardwareMap.tryGet(DcMotorEx.class, "intakeMotor");
        Limelight limelight = null;
        String limelightError = "";
        try {
            limelight = new Limelight(hardwareMap);
            limelight.useAprilTagPipeline();
        } catch (Exception e) {
            limelightError = e.getClass().getSimpleName();
        }

        telemetry.addLine("PRE-MATCH CHECK");
        telemetry.addLine("Take the balls out and give the robot ~1 ft of room: it drives forward / back and turns.");
        telemetry.addLine("Press play to start.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        // Battery, with nothing running
        double volts = robot.getBatteryVoltage();
        add(volts >= BATTERY_GOOD_VOLTS ? 0 : volts >= BATTERY_LOW_VOLTS ? 1 : 2, "Battery",
                String.format(Locale.US, "%.2f V%s", volts, volts < BATTERY_GOOD_VOLTS ? " (swap it before a match)" : ""));

        // Pinpoint
        if (pinpoint == null) {
            add(2, "Pinpoint", "not in the robot config");
        } else {
            ElapsedTime t = new ElapsedTime();
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            while (opModeIsActive() && status != GoBildaPinpointDriver.DeviceStatus.READY && t.seconds() < 1.5) {
                pinpoint.update();
                status = pinpoint.getDeviceStatus();
            }
            add(status == GoBildaPinpointDriver.DeviceStatus.READY ? 0 : 2, "Pinpoint", status.toString());
        }

        // Control Hub IMU (tilt check only)
        double tilt = hubTilt.readTiltDeg();
        add(hubTilt.isFound() && Double.isFinite(tilt) ? 0 : 1, "Hub IMU", hubTilt.isFound()
                ? hubTilt.description + (Double.isFinite(tilt) ? ", reads OK" : ", READ FAILED")
                : "not in the robot config, teleop skips its tilt check (add the hub's IMU as \"imu\" on I2C bus 0)");

        // Limelight: answers, and tag frames for up to 1 s
        if (limelight == null) {
            add(2, "Limelight", "not found (" + limelightError + ")");
        } else if (!limelight.isConnected()) {
            add(2, "Limelight", "NOT ANSWERING, check the config address / USB port (" + limelight.getConnectionInfo() + ")");
        } else {
            ElapsedTime t = new ElapsedTime();
            int frames = 0, tags = 0;
            while (opModeIsActive() && t.seconds() < 1) {
                limelight.update();
                if (limelight.isNewFrame()) {
                    frames++;
                    tags = Math.max(tags, limelight.getFiducialResults().size());
                }
                sleep(10);
            }
            add(0, "Limelight", frames > 0 ? String.format(Locale.US, "answers, %d tag frames in 1 s, up to %d tags",
                    frames, tags) : "answers, no tags in view (point it at a HIVE tag to check the frames)");
        }

        // Each drive wheel alone: it must turn, and its encoder must agree with the power's sign
        DcMotorEx[] wheels = robot.getDriveMotors();
        for (int i = 0; i < 4 && opModeIsActive(); i++) {
            double[] powers = new double[4];
            powers[i] = WHEEL_POWER;
            double speed = runFor(new MotorPowers(powers[0], powers[1], powers[2], powers[3]), WHEEL_SECONDS, wheels[i]);
            String what = String.format(Locale.US, "%.0f ticks/s at power %.2f", speed, WHEEL_POWER);
            if (Math.abs(speed) < WHEEL_MIN_TICKS_PER_SECOND) {
                add(2, "Wheel " + WHEEL_NAMES[i], what + ", NOT TURNING (cable, encoder or motor)");
            } else if (speed < 0) {
                add(2, "Wheel " + WHEEL_NAMES[i], what + ", BACKWARDS (direction in Robot or encoder cable)");
            } else {
                add(0, "Wheel " + WHEEL_NAMES[i], what);
            }
            sleep(150);
        }

        // Drive forward (toward the intake) then back, the pods must see it the right way
        if (pinpoint != null && opModeIsActive()) {
            double forward = driveAndMeasure(DRIVE_POWER, 0, DRIVE_SECONDS);
            sleep(200);
            double back = driveAndMeasure(-DRIVE_POWER, 0, DRIVE_SECONDS);
            String what = String.format(Locale.US, "pods saw %+.1f in forward, %+.1f in back", forward, back);
            if (forward > DRIVE_MIN_INCHES && back < -DRIVE_MIN_INCHES) {
                add(0, "Drive + pods", what);
            } else if (forward < -DRIVE_MIN_INCHES && back > DRIVE_MIN_INCHES) {
                add(2, "Drive + pods", what + ", REVERSED (pod directions or drive directions)");
            } else {
                add(2, "Drive + pods", what + ", too little (wheels slipping, pods off the floor or unplugged)");
            }
            sleep(200);
            // Counterclockwise (left) then back
            double left = turnAndMeasure(-TURN_POWER, TURN_SECONDS);
            sleep(200);
            double right = turnAndMeasure(TURN_POWER, TURN_SECONDS);
            what = String.format(Locale.US, "heading %+.0f deg left turn, %+.0f deg right turn", left, right);
            if (left > TURN_MIN_DEG && right < -TURN_MIN_DEG) {
                add(0, "Turn + heading", what);
            } else if (left < -TURN_MIN_DEG && right > TURN_MIN_DEG) {
                add(2, "Turn + heading", what + ", REVERSED");
            } else {
                add(2, "Turn + heading", what + ", too little");
            }
        }

        // Intake
        if (intake == null) {
            add(2, "Intake", "not in the robot config");
        } else if (opModeIsActive()) {
            ElapsedTime t = new ElapsedTime();
            double speed = 0, amps = 0;
            while (opModeIsActive() && t.seconds() < INTAKE_SECONDS) {
                clearCache();
                robot.setIntakePower(INTAKE_POWER);
                speed = intake.getVelocity();
                amps = Math.max(amps, intake.getCurrent(CurrentUnit.AMPS));
                show("intake");
            }
            robot.setIntakePower(0);
            String what = String.format(Locale.US, "%.0f ticks/s, up to %.1f A", Math.abs(speed), amps);
            add(Math.abs(speed) >= INTAKE_MIN_TICKS_PER_SECOND ? 0 : 2, "Intake",
                    Math.abs(speed) >= INTAKE_MIN_TICKS_PER_SECOND ? what : what + ", NOT TURNING (jammed or unplugged)");
        }

        // Flywheel to speed
        if (robot.shootMotor == null) {
            add(2, "Flywheel", "not in the robot config");
        } else if (opModeIsActive()) {
            robot.setShooterVoltage(robot.getBatteryVoltage());
            ElapsedTime t = new ElapsedTime();
            double reached = Double.NaN, rpm = 0;
            while (opModeIsActive() && t.seconds() < FLYWHEEL_TIMEOUT) {
                clearCache();
                robot.setShootRPMRamped(FLYWHEEL_RPM);
                rpm = robot.getShootRPM();
                if (Double.isNaN(reached) && Math.abs(rpm - FLYWHEEL_RPM) <= FLYWHEEL_TOLERANCE) {
                    reached = t.seconds();
                }
                // Held 0.5 s after it got there, to see it stay
                if (!Double.isNaN(reached) && t.seconds() > reached + 0.5) {
                    break;
                }
                show("flywheel");
            }
            robot.setShootPower(0);
            if (Double.isNaN(reached)) {
                add(2, "Flywheel", String.format(Locale.US, "only %.0f of %.0f RPM in %.0f s", rpm, FLYWHEEL_RPM,
                        FLYWHEEL_TIMEOUT));
            } else {
                add(0, "Flywheel", String.format(Locale.US, "%.0f RPM in %.1f s, %.0f at the end", FLYWHEEL_RPM,
                        reached, rpm));
            }
        }

        // Manual: transfer and flower, watched by the driver
        boolean xLast = false, yLast = false, flowerDown = false;
        ElapsedTime transferTimer = new ElapsedTime();
        boolean transferOn = false;
        while (opModeIsActive()) {
            if (gamepad1.x && !xLast) {
                transferOn = true;
                transferTimer.reset();
            }
            if (gamepad1.y && !yLast) {
                flowerDown = !flowerDown;
            }
            xLast = gamepad1.x;
            yLast = gamepad1.y;
            if (transferOn && transferTimer.seconds() > TRANSFER_SECONDS) {
                transferOn = false;
            }
            robot.setShootFeedPower(transferOn ? 1 : 0);
            if (robot.flowerServo != null) {
                robot.setFlowerState(flowerDown ? 1 : 0);
            }
            telemetry.addData("RESULT", fails > 0 ? "%d FAILED, %d warnings" : warns > 0 ? "all passed, %2$d warnings"
                    : "ALL PASSED", fails, warns);
            for (String r : results) {
                telemetry.addLine(r);
            }
            telemetry.addLine("Watch: g1 x = run the transfer " + TRANSFER_SECONDS + " s, g1 y = flower "
                    + (flowerDown ? "up" : "down"));
            telemetry.update();
        }
        robot.setShootFeedPower(0);
    }

    // level 0 pass, 1 warn, 2 fail
    private void add(int level, String name, String what) {
        if (level == 2) fails++;
        if (level == 1) warns++;
        results.add((level == 0 ? "ok    " : level == 1 ? "WARN  " : "FAIL  ") + name + ": " + what);
        show(name);
    }

    private void show(String running) {
        telemetry.addData("Checking", running);
        for (String r : results) {
            telemetry.addLine(r);
        }
        telemetry.update();
    }

    private void clearCache() {
        for (int i = 0; i < hubs.size(); i++) {
            hubs.get(i).clearBulkCache();
        }
    }

    // Runs the wheels at these powers for this long, returns the motor's speed at the end, ticks/s
    private double runFor(MotorPowers mp, double seconds, DcMotorEx motor) {
        ElapsedTime t = new ElapsedTime();
        double speed = 0;
        while (opModeIsActive() && t.seconds() < seconds) {
            clearCache();
            robot.setPowers(mp);
            speed = motor.getVelocity();
        }
        robot.setPowers(new MotorPowers());
        return speed;
    }

    // Drives robot-forward at this power, returns how far the pods moved along the robot's forward, inches
    private double driveAndMeasure(double forward, double right, double seconds) {
        clearCache();
        robot.pinpointUpdate();
        double x0 = robot.getPinpointX(), y0 = robot.getPinpointY(), h0 = robot.pinpointAngle();
        ElapsedTime t = new ElapsedTime();
        MotorPowers mp = new MotorPowers();
        while (opModeIsActive() && t.seconds() < seconds) {
            clearCache();
            robot.pinpointUpdate();
            robot.setPowers(Mechanumdrive.setMotorPowers(forward, right, 0, mp));
        }
        robot.setPowers(new MotorPowers());
        sleep(250);
        robot.pinpointUpdate();
        double dx = robot.getPinpointX() - x0, dy = robot.getPinpointY() - y0;
        return (dx * Math.cos(h0) + dy * Math.sin(h0)) / MM_PER_INCH;
    }

    // Turns at this clockwise power, returns the heading change, degrees counterclockwise
    private double turnAndMeasure(double clockwise, double seconds) {
        clearCache();
        robot.pinpointUpdate();
        double h0 = robot.pinpointAngle();
        ElapsedTime t = new ElapsedTime();
        MotorPowers mp = new MotorPowers();
        while (opModeIsActive() && t.seconds() < seconds) {
            clearCache();
            robot.pinpointUpdate();
            robot.setPowers(Mechanumdrive.setMotorPowers(0, 0, clockwise, mp));
        }
        robot.setPowers(new MotorPowers());
        sleep(250);
        robot.pinpointUpdate();
        return Math.toDegrees(Math.IEEEremainder(robot.pinpointAngle() - h0, 2 * Math.PI));
    }
}
