package org.firstinspires.ftc.teamcode.TeleOp;

import android.util.Log;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.ButtonMaps.WorkingBotButtonMap;
import org.firstinspires.ftc.teamcode.MotorPowers;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Shooter.ShotCounter;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

// Robot stands still, intake and transfer run nonstop, flywheel at one RPM. After BALLS_PER_STEP shots it goes up
// STEP_RPM, from START_RPM to END_RPM (teleop shoots about 186-240, 30-84 in). For side video against a distance grid.
// Feed stops while the flywheel gets to a new RPM, so no ball leaves between two steps.
// g1: A pause / resume feed, dpad right next step, dpad left last step, B redo this step (count back to 0)
// Every ball goes to rpm_sweep_log.csv (saved each ball) and logcat tag RpmSweep. Ball N in the video = row N
@TeleOp(name = "RpmSweepShootTest", group = "Tuning")
public class RpmSweepShootTest extends LinearOpMode {
    // ---------------- Tuning ----------------
    public static double START_RPM = 180;
    public static double END_RPM = 250;
    public static double STEP_RPM = 5;
    public static int BALLS_PER_STEP = 4;
    // Feed starts once the RPM is within this of the target for SETTLE_TIME seconds
    public static double SETTLED_RPM = 3;
    public static double SETTLE_TIME = 0.4;
    // Shots still count this long after the feed stops
    public static double COUNT_AFTER_FEED_SECONDS = 0.4;
    public static double INTAKE_POWER = WorkingBotButtonMap.SHOOT_INTAKE_POWER;
    public static double TRANSFER_POWER = WorkingBotButtonMap.SHOOT_TRANSFER_POWER;
    public static double VOLTAGE_READ_SECONDS = 0.25;
    // ----------------------------------------

    private Robot robot;
    private File logFile;

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap, 10);
        boolean originalFlag = Robot.USE_CUSTOM_FLYWHEEL;
        int steps = (int) Math.floor((END_RPM - START_RPM) / STEP_RPM + 1e-6) + 1;

        telemetry.addLine(String.format(Locale.US, "RPM sweep %.0f to %.0f by %.0f: %d steps, %d balls each = %d balls",
                START_RPM, END_RPM, STEP_RPM, steps, BALLS_PER_STEP, steps * BALLS_PER_STEP));
        telemetry.addLine("Start the video first. Feed balls into the intake any time, it waits at each step");
        telemetry.addLine("A pause/resume, dpad right/left step, B redo step");
        telemetry.update();
        waitForStart();

        robot.setPowers(new MotorPowers());
        robot.setFlowerState(0);
        Robot.USE_CUSTOM_FLYWHEEL = true;
        logFile = AppUtil.getInstance().getSettingsFile("rpm_sweep_log.csv");
        ReadWriteFile.writeFile(logFile,
                "ball,t,step,target_rpm,ball_in_step,pre_rpm,pre_target,rpm_at_count,volts\n");
        double volts = robot.getBatteryVoltage();
        robot.setShooterVoltage(volts);
        ElapsedTime voltageTimer = new ElapsedTime();
        ElapsedTime clock = new ElapsedTime();
        ShotCounter counter = new ShotCounter(robot.shootMotor);

        int step = 0;
        int ballsThisStep = 0;
        int totalBalls = 0;
        int lastShots = 0;
        boolean paused = false;
        double settledSince = -1;
        double lastFeedTime = Double.NEGATIVE_INFINITY;
        boolean lastA = false, lastB = false, lastRight = false, lastLeft = false;

        try {
            while (opModeIsActive()) {
                for (LynxModule hub : robot.hubs) {
                    hub.clearBulkCache();
                }
                double t = clock.seconds();

                // Buttons
                boolean stepChanged = false;
                if (gamepad1.a && !lastA) {
                    paused = !paused;
                }
                if (gamepad1.dpad_right && !lastRight && step < steps) {
                    step++;
                    stepChanged = true;
                }
                if (gamepad1.dpad_left && !lastLeft && step > 0) {
                    step--;
                    stepChanged = true;
                }
                if (gamepad1.b && !lastB) {
                    stepChanged = true;
                }
                lastA = gamepad1.a;
                lastB = gamepad1.b;
                lastRight = gamepad1.dpad_right;
                lastLeft = gamepad1.dpad_left;
                if (stepChanged) {
                    ballsThisStep = 0;
                    settledSince = -1;
                    lastFeedTime = Double.NEGATIVE_INFINITY;
                    Log.i("RpmSweep", String.format(Locale.US, "step %d by hand", step + 1));
                }

                boolean done = step >= steps;
                double target = done ? 0 : START_RPM + step * STEP_RPM;
                robot.setShootRPMRamped(target);
                if (voltageTimer.seconds() >= VOLTAGE_READ_SECONDS) {
                    volts = robot.getBatteryVoltage();
                    robot.setShooterVoltage(volts);
                    voltageTimer.reset();
                }
                double rpm = robot.getShootRPM();

                // Feed only once the flywheel holds the new target
                boolean near = !done && !robot.isShooterRamping() && Math.abs(rpm - target) <= SETTLED_RPM;
                if (!near) {
                    settledSince = -1;
                } else if (settledSince < 0) {
                    settledSince = t;
                }
                // Once feeding, a ball's dip doesn't stop the feed
                boolean ready = !done && (lastFeedTime >= t - 0.05 || (settledSince >= 0 && t - settledSince >= SETTLE_TIME));
                boolean feed = ready && !paused;
                if (feed) {
                    lastFeedTime = t;
                }
                robot.setIntakePower(feed ? INTAKE_POWER : 0);
                robot.setShootFeedPower(feed ? TRANSFER_POWER : 0);

                boolean counting = !done && t - lastFeedTime <= COUNT_AFTER_FEED_SECONDS && !robot.isShooterRamping();
                counter.update(rpm, target, t, counting);
                int shots = counter.getShots();
                if (shots > lastShots && !done) {
                    for (int i = lastShots; i < shots; i++) {
                        totalBalls++;
                        ballsThisStep++;
                        String row = String.format(Locale.US, "%d,%.3f,%d,%.1f,%d,%.2f,%.2f,%.2f,%.2f\n",
                                totalBalls, t, step + 1, target, ballsThisStep, counter.getShotPreRpm(),
                                counter.getShotPreTarget(), rpm, volts);
                        appendRow(row);
                        Log.i("RpmSweep", "ball " + row.trim());
                    }
                    if (ballsThisStep >= BALLS_PER_STEP) {
                        // Next RPM, feed stops until it is there
                        step++;
                        ballsThisStep = 0;
                        settledSince = -1;
                        lastFeedTime = Double.NEGATIVE_INFINITY;
                    }
                }
                lastShots = shots;

                if (done) {
                    telemetry.addLine("ALL DONE, " + totalBalls + " balls. Stop the op mode");
                } else {
                    telemetry.addLine(String.format(Locale.US, ">>> %.0f RPM <<<   step %d of %d", target, step + 1, steps));
                    telemetry.addData("Ball", "%d of %d this step (next ball = #%d)",
                            ballsThisStep, BALLS_PER_STEP, totalBalls + 1);
                    telemetry.addData("Feed", paused ? "PAUSED (A)" : feed ? "ON" : "waiting for speed");
                }
                telemetry.addData("Flywheel", "target %.0f rpm %.1f", target, rpm);
                telemetry.addData("Battery", "%.2f V", volts);
                telemetry.update();
            }
        } finally {
            Robot.USE_CUSTOM_FLYWHEEL = originalFlag;
            robot.setShootRPMRamped(0);
            robot.setIntakePower(0);
            robot.setShootFeedPower(0);
        }
    }

    private void appendRow(String row) {
        try (FileWriter writer = new FileWriter(logFile, true)) {
            writer.append(row);
        } catch (IOException e) {
            Log.e("RpmSweep", "couldn't save row", e);
        }
    }
}
