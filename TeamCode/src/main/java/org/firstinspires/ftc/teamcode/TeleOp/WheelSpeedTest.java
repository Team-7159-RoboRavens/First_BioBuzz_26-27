package org.firstinspires.ftc.teamcode.TeleOp;

import android.util.Log;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.MotorPowers;
import org.firstinspires.ftc.teamcode.Robot;

import java.text.SimpleDateFormat;
import java.util.Arrays;
import java.util.Date;
import java.util.Locale;

// Drive wheels in the air: spins them at set powers and logs RPM, current and battery volts, to find a wheel that's
// slow (friction, a bad wire or connector, a weak motor). Hold the robot up or put it on a box, wheels off the ground.
// Steps: all 4 at 0.25 / 0.5 / 0.75 / 1.0 forward, 1.0 backward, then each wheel alone at 1.0, then a coast down
// (power off, no brake) from full speed. Per wheel it shows RPM per volt (compare the wheels, and against KV in
// InputHandling), current at full speed (friction) and coast down time (longer = less friction).
// Saves WheelSpeedTest_<MMdd_HHmmss>_loops.csv and ..._summary.csv to /sdcard/FIRST/settings/
@TeleOp(name = "WheelSpeedTest", group = "Tuning")
public class WheelSpeedTest extends LinearOpMode {
    // Seconds at each power, the last SAMPLE_SECONDS of it are averaged (the rest is spin up)
    public static double STEP_SECONDS = 3.0;
    public static double SAMPLE_SECONDS = 1.5;
    public static double[] POWERS = {0.25, 0.5, 0.75, 1.0};
    // Coast down: from this share of the full speed to COAST_END_SHARE, seconds. Gives up after COAST_MAX_SECONDS
    public static double COAST_START_SHARE = 0.9;
    public static double COAST_END_SHARE = 0.1;
    public static double COAST_MAX_SECONDS = 6;
    // A wheel this far under the other wheels' median (RPM per volt) or over it (current) is flagged
    public static double SLOW_SHARE = 0.05;
    public static double HIGH_CURRENT_SHARE = 0.3;
    // Same as InputHandling
    private static final double TICKS = 1075.2;
    // InputHandling's measured volts per RPM, so 1 / KV = RPM per volt the drive code expects
    private static final double[] KV = {0.034303, 0.033910, 0.032635, 0.035025};
    private static final String[] NAMES = {"lf", "rf", "lb", "rb"};

    private Robot robot;
    private DcMotorEx[] motors;
    private final ElapsedTime clock = new ElapsedTime();
    private final StringBuilder rows = new StringBuilder();
    private final StringBuilder summary = new StringBuilder();
    private String fileBase;

    // Averages of the sample part of one step
    private static class Step {
        String name;
        double power;
        double volts;
        double[] rpm = new double[4];
        double[] amps = new double[4];
    }

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap, 10);
        // Every power step has to be sent
        robot.powerResendThreshold = 0;
        motors = robot.getDriveMotors();
        fileBase = "WheelSpeedTest_" + new SimpleDateFormat("MMdd_HHmmss", Locale.US).format(new Date());
        rows.append("time_s,step,power,voltage,lf_rpm,rf_rpm,lb_rpm,rb_rpm,lf_amps,rf_amps,lb_amps,rb_amps,total_amps\n");
        summary.append("step,power,voltage,wheel,rpm,amps,rpm_per_volt,expected_rpm_per_volt,share_of_expected\n");

        telemetry.addLine("WHEELS OFF THE GROUND. All 4 drive wheels spin up to full power, forward and backward");
        telemetry.addLine("Takes about 40 s. Press stop at any time");
        telemetry.update();
        waitForStart();
        clock.reset();

        Step[] all = new Step[POWERS.length];
        for (int i = 0; i < POWERS.length && opModeIsActive(); i++) {
            all[i] = runStep("all_fwd", POWERS[i], new boolean[]{true, true, true, true});
        }
        Step back = opModeIsActive() ? runStep("all_back", -1.0, new boolean[]{true, true, true, true}) : null;
        Step[] alone = new Step[4];
        for (int w = 0; w < 4 && opModeIsActive(); w++) {
            boolean[] on = new boolean[4];
            on[w] = true;
            alone[w] = runStep("alone_" + NAMES[w], 1.0, on);
        }
        double[] coast = opModeIsActive() ? coastDown() : null;
        stopWheels();

        // Results: RPM per volt at full power (all 4 on), alone, current at full, coast down
        Step full = all[POWERS.length - 1];
        String[] lines = new String[4];
        if (full != null) {
            double[] perVolt = new double[4];
            double[] alonePerVolt = new double[4];
            for (int w = 0; w < 4; w++) {
                perVolt[w] = Math.abs(full.rpm[w]) / (full.power * full.volts);
                alonePerVolt[w] = alone[w] == null ? Double.NaN : Math.abs(alone[w].rpm[w]) / alone[w].volts;
            }
            double medPerVolt = median(perVolt);
            double medAmps = median(abs(full.amps));
            for (int w = 0; w < 4; w++) {
                double expected = 1 / KV[w];
                String flag = "";
                if (perVolt[w] < medPerVolt * (1 - SLOW_SHARE)) flag += " SLOW";
                if (Math.abs(full.amps[w]) > medAmps * (1 + HIGH_CURRENT_SHARE)) flag += " HIGH CURRENT";
                lines[w] = String.format(Locale.US,
                        "%s %.1f RPM/V (%.0f%% of drive code's), alone %.1f, %.2f A, coast %.2f s%s",
                        NAMES[w], perVolt[w], 100 * perVolt[w] / expected, alonePerVolt[w], Math.abs(full.amps[w]),
                        coast == null ? Double.NaN : coast[w], flag);
                Log.i("WheelSpeed", lines[w]);
            }
            Log.i("WheelSpeed", String.format(Locale.US, "battery %.2f V at full power, all 4 on", full.volts));
            if (coast != null) {
                summary.append(String.format(Locale.US, "coast_down,0,,%s\n", Arrays.toString(coast)
                        .replace("[", "").replace("]", "").replace(" ", "")));
            }
            // Battery + wiring resistance: volts lost per amp between the lowest and highest step
            Step low = all[0];
            double dI = sum(abs(full.amps)) - sum(abs(low.amps));
            double ohms = dI > 1 ? (low.volts - full.volts) / dI : Double.NaN;
            summary.append(String.format(Locale.US, "resistance_ohms,,,%.4f\n", ohms));
            Log.i("WheelSpeed", String.format(Locale.US, "battery + wiring about %.3f ohm", ohms));
            save();
            while (opModeIsActive()) {
                telemetry.addLine("Full power, all 4 wheels (compare the wheels to each other)");
                for (String line : lines) telemetry.addLine(line);
                telemetry.addData("Battery at full power", "%.2f V", full.volts);
                telemetry.addData("Battery + wiring", "%.3f ohm (volts lost per amp)", ohms);
                telemetry.addLine("Saved " + fileBase + "_loops.csv / _summary.csv");
                telemetry.update();
                idle();
            }
        } else {
            save();
        }
    }

    // Holds one power on the chosen wheels, logs every loop, returns the averages of the sample part
    private Step runStep(String name, double power, boolean[] on) {
        Step s = new Step();
        s.name = name;
        s.power = power;
        MotorPowers mp = new MotorPowers();
        mp.lf = on[0] ? power : 0;
        mp.rf = on[1] ? power : 0;
        mp.lb = on[2] ? power : 0;
        mp.rb = on[3] ? power : 0;
        robot.setPowers(mp);
        double start = clock.seconds();
        int n = 0;
        while (opModeIsActive() && clock.seconds() - start < STEP_SECONDS) {
            double[] rpm = new double[4];
            double[] amps = new double[4];
            double volts = read(rpm, amps);
            log(name, power, volts, rpm, amps);
            if (clock.seconds() - start > STEP_SECONDS - SAMPLE_SECONDS) {
                n++;
                s.volts += volts;
                for (int w = 0; w < 4; w++) {
                    s.rpm[w] += rpm[w];
                    s.amps[w] += amps[w];
                }
            }
            telemetry.addData("Step", "%s power %.2f", name, power);
            telemetry.addData("Battery", "%.2f V", volts);
            for (int w = 0; w < 4; w++) {
                telemetry.addData(NAMES[w], "%.0f RPM %.2f A", rpm[w], amps[w]);
            }
            telemetry.update();
        }
        if (n > 0) {
            s.volts /= n;
            for (int w = 0; w < 4; w++) {
                s.rpm[w] /= n;
                s.amps[w] /= n;
                if (on[w]) {
                    double perVolt = Math.abs(s.rpm[w]) / (Math.abs(power) * s.volts);
                    summary.append(String.format(Locale.US, "%s,%.2f,%.2f,%s,%.1f,%.2f,%.2f,%.2f,%.3f\n", name, power,
                            s.volts, NAMES[w], s.rpm[w], s.amps[w], perVolt, 1 / KV[w], perVolt * KV[w]));
                }
            }
        }
        stopWheels();
        sleep(500);
        return s;
    }

    // Full power, then power off with no brake: seconds from COAST_START_SHARE to COAST_END_SHARE of the speed
    private double[] coastDown() {
        for (DcMotorEx m : motors) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        MotorPowers mp = new MotorPowers();
        mp.lf = mp.rf = mp.lb = mp.rb = 1.0;
        robot.setPowers(mp);
        double start = clock.seconds();
        double[] rpm = new double[4];
        double[] amps = new double[4];
        while (opModeIsActive() && clock.seconds() - start < STEP_SECONDS) {
            log("coast_spin", 1.0, read(rpm, amps), rpm, amps);
        }
        double[] top = abs(rpm);
        robot.setPowers(new MotorPowers());
        double[] startT = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        double[] result = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        start = clock.seconds();
        int done = 0;
        while (opModeIsActive() && done < 4 && clock.seconds() - start < COAST_MAX_SECONDS) {
            double volts = read(rpm, amps);
            log("coast", 0, volts, rpm, amps);
            double t = clock.seconds();
            for (int w = 0; w < 4; w++) {
                double share = Math.abs(rpm[w]) / top[w];
                if (Double.isNaN(startT[w]) && share <= COAST_START_SHARE) startT[w] = t;
                if (!Double.isNaN(startT[w]) && Double.isNaN(result[w]) && share <= COAST_END_SHARE) {
                    result[w] = t - startT[w];
                    done++;
                }
            }
            telemetry.addData("Step", "coast down, %d of 4 stopped", done);
            telemetry.update();
        }
        for (DcMotorEx m : motors) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return result;
    }

    // Fills rpm and amps, returns battery volts. Current and volts are separate hub reads, fine for a test
    private double read(double[] rpm, double[] amps) {
        for (LynxModule hub : robot.hubs) hub.clearBulkCache();
        for (int w = 0; w < 4; w++) {
            rpm[w] = motors[w].getVelocity() * 60 / TICKS;
            amps[w] = motors[w].getCurrent(CurrentUnit.AMPS);
        }
        return robot.getBatteryVoltage();
    }

    private void log(String step, double power, double volts, double[] rpm, double[] amps) {
        rows.append(String.format(Locale.US, "%.3f,%s,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
                clock.seconds(), step, power, volts, rpm[0], rpm[1], rpm[2], rpm[3],
                amps[0], amps[1], amps[2], amps[3], sum(abs(amps))));
    }

    private void stopWheels() {
        robot.setPowers(new MotorPowers());
    }

    private void save() {
        try {
            ReadWriteFile.writeFile(AppUtil.getInstance().getSettingsFile(fileBase + "_loops.csv"), rows.toString());
            ReadWriteFile.writeFile(AppUtil.getInstance().getSettingsFile(fileBase + "_summary.csv"), summary.toString());
            Log.i("WheelSpeed", "saved " + fileBase);
        } catch (RuntimeException e) {
            Log.e("WheelSpeed", "could not save " + fileBase, e);
        }
    }

    private static double[] abs(double[] a) {
        double[] r = new double[a.length];
        for (int i = 0; i < a.length; i++) r[i] = Math.abs(a[i]);
        return r;
    }

    private static double sum(double[] a) {
        double s = 0;
        for (double v : a) s += v;
        return s;
    }

    private static double median(double[] a) {
        double[] s = a.clone();
        Arrays.sort(s);
        return (s[1] + s[2]) / 2;
    }
}
