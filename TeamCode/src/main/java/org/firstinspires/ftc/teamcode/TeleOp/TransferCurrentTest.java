package org.firstinspires.ftc.teamcode.TeleOp;

import android.util.Log;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.commands.core.LynxGetADCCommand;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.ButtonMaps.WorkingBotButtonMap;
import org.firstinspires.ftc.teamcode.MotorPowers;
import org.firstinspires.ftc.teamcode.Robot;

import java.io.File;
import java.util.Locale;

// Can the servo current tell when the transfer wheel is squeezing a ball? Tries the auto preload idea:
// pulse the transfer for the preload time every PULSE_PERIOD, stop pulsing once a pulse reads high, until the next shot.
// After a shot the last FEED_END_WINDOW of the feed decides if a ball is still under the wheel.
// The first CALIBRATION_PULSES pulses set the free spin current, so start with no ball under the wheel. A ball is
// current over free spin (2026-12-19 first run compared to the transfer stopped: every empty pulse read as a ball).
// Current = each hub's servo port total (the hub can't read one port). Read every loop here, the real one would only
// read while the transfer spins. Robot stays still.
// g1: RT = intake, hold RB = shoot feed (transfer + intake), hold A = transfer and intake back, B = auto pulse on/off,
//     LB = clear "preloaded" (pulse again), dpad up = one manual preload step, Y = flower up/down,
//     X = flywheel on/off (starts on at FLYWHEEL_RPM), dpad left = calibrate free spin again (empty the transfer first),
//     dpad right = log a numbered marker (write down what you did)
// Logcat tags: TransferLog (CSV row per loop), TransferPulse (one line per pulse), TransferEvent
// Rows are saved to transfer_current_log.csv in the FIRST/settings folder on stop
@TeleOp(name = "TransferCurrentTest", group = "Tuning")
public class TransferCurrentTest extends LinearOpMode {
    // ---------------- Tuning ----------------
    // Pulse: power, length (2.5x g2 y's preload step) and how often
    public static double PULSE_POWER = WorkingBotButtonMap.SHOOT_TRANSFER_POWER;
    public static double PULSE_SECONDS = 2.5 * WorkingBotButtonMap.TRANSFER_STEP_SECONDS;
    public static double PULSE_PERIOD = 2.0;
    // Part of each pulse whose mean current decides (2026-12-19 run 2: spin-up spike until ~0.12-0.15 s, a ball
    // 1-2 A at 0.15-0.30 s; single reads jump to 2.5-5.5 A with no ball, so the peak can't be used)
    public static double DETECT_START_SECONDS = 0.15;
    public static double DETECT_END_SECONDS = 0.35;
    // Empty pulses at the start (and after dpad left) that set the free spin current
    public static int CALIBRATION_PULSES = 3;
    // Window mean this far over free spin = ball. Run 2: ball 0.68-1.55 A, empty 0.04-0.44 A, free spin ~0.2
    public static double LOADED_AMPS = 0.35;
    // Shoot feed: power, and the end of the feed that decides if a ball is still under the wheel
    public static double FEED_POWER = WorkingBotButtonMap.SHOOT_TRANSFER_POWER;
    public static double FEED_INTAKE_POWER = WorkingBotButtonMap.SHOOT_INTAKE_POWER;
    public static double FEED_END_WINDOW = 0.1;
    public static double REVERSE_POWER = WorkingBotButtonMap.SHOOT_TRANSFER_POWER;
    // No pulse starts this long after a flower command
    public static double FLOWER_MOVE_SECONDS = 0.4;
    // Idle current: averaged while the transfer has been off this long and the flower is still
    public static double IDLE_SETTLE_SECONDS = 0.15;
    public static double IDLE_BLEND = 0.05;
    // Low so a ball pushed into it doesn't fly, code RPM (real / 13.7)
    public static double FLYWHEEL_RPM = 50;
    public static double RESEND_SECONDS = 0.1;
    // ----------------------------------------

    private static final String HEADER = "t,dt_ms,state,transfer,intake,flower_down,flower_moving,amps_total,"
            + "amps_hubs,idle_amps,pulse,pulse_t,loaded,auto,rpm,marker";
    private static final int MAX_FILE_ROWS = 60000;
    private static final int FEED_RING = 64;

    private Robot robot;
    private final StringBuilder row = new StringBuilder();
    private final StringBuilder file = new StringBuilder();
    private int fileRows = 0;
    private double[] hubAmps;

    // Pulse state
    private boolean autoOn = true;
    private boolean loaded = false;
    private boolean pulseActive = false;
    private double pulseStart = 0;
    private double nextPulseTime = 0;
    private int pulseCount = 0;
    private double pulsePeak, pulseSum;
    private int pulseN;
    private boolean pulseFlower;
    private double idleAmps = Double.NaN;
    private double freeSpinMean = Double.NaN;
    private double freeSpinPeak = Double.NaN;
    private int calibrationLeft;
    private double calPeakSum, calMeanSum;
    private int calN;
    private String lastPulse = "none yet";

    // Feed and manual step
    private boolean feeding = false, reversing = false;
    private double feedStart = 0;
    private final double[] feedT = new double[FEED_RING];
    private final double[] feedA = new double[FEED_RING];
    private int feedHead = 0, feedCount = 0;
    private String lastFeed = "none yet";
    private double stepEnd = -1;
    private double transferOffSince = 0;

    private boolean flowerDown = false;
    private double flowerMoveUntil = 0;
    private boolean flywheelOn = true;
    private int marker = 0;
    private boolean lastB, lastLB, lastUp, lastY, lastX, lastRight, lastLeft;

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap, 10);
        startCalibration();
        hubAmps = new double[robot.hubs.size()];
        telemetry.addLine("Robot stays still. RT intake, RB feed, A back, B auto on/off, LB clear preloaded");
        telemetry.addLine("dpad up manual step, Y flower, X flywheel, dpad left calibrate, dpad right marker");
        telemetry.addLine("START WITH NO BALL UNDER THE TRANSFER: the first pulses measure free spin");
        telemetry.addData("Transfer servo", robot.transferServo.getConnectionInfo());
        for (LynxModule hub : robot.hubs) {
            telemetry.addData("Hub", "%s %s", hub.getDeviceName(), hub.getConnectionInfo());
        }
        telemetry.update();
        waitForStart();

        Log.i("TransferLog", HEADER);
        file.append(HEADER).append('\n');
        Log.i("TransferEvent", String.format(Locale.US, "start pulse %.2f s at %.2f every %.2f s, loaded > %.2f A",
                PULSE_SECONDS, PULSE_POWER, PULSE_PERIOD, LOADED_AMPS));
        robot.setPowers(new MotorPowers());
        robot.setFlowerState(0);
        flowerMoveUntil = FLOWER_MOVE_SECONDS;
        nextPulseTime = FLOWER_MOVE_SECONDS;
        ElapsedTime clock = new ElapsedTime();
        ElapsedTime resendTimer = new ElapsedTime();
        robot.setShooterVoltage(robot.getBatteryVoltage());
        double lastTime = 0;

        while (opModeIsActive()) {
            for (LynxModule hub : robot.hubs) {
                hub.clearBulkCache();
            }
            double t = clock.seconds();
            double dt = Math.max(1e-3, t - lastTime);
            lastTime = t;
            double amps = readServoAmps();
            handleButtons(t);

            boolean flowerMoving = t < flowerMoveUntil;
            double transfer = 0;
            double intake = gamepad1.right_trigger;
            String state;
            boolean rb = gamepad1.right_bumper, a = gamepad1.a;

            // Feed ended: the end of it decides if a ball is still under the wheel
            if (feeding && !rb) {
                endFeed(t);
            }
            if (reversing && !a) {
                reversing = false;
                loaded = false;
                nextPulseTime = t;
                Log.i("TransferEvent", String.format(Locale.US, "t=%.3f reverse end, pulsing again", t));
            }

            if (a) {
                cancelPulse(t, "reverse");
                reversing = true;
                transfer = -REVERSE_POWER;
                intake = WorkingBotButtonMap.REVERSE_INTAKE_POWER;
                state = "reverse";
            } else if (rb) {
                cancelPulse(t, "feed");
                if (!feeding) {
                    feeding = true;
                    feedStart = t;
                    feedCount = 0;
                    Log.i("TransferEvent", String.format(Locale.US, "t=%.3f feed start", t));
                }
                feedT[feedHead] = t;
                feedA[feedHead] = amps;
                feedHead = (feedHead + 1) % FEED_RING;
                feedCount = Math.min(FEED_RING, feedCount + 1);
                transfer = FEED_POWER;
                intake = FEED_INTAKE_POWER;
                state = "feed";
            } else if (t < stepEnd) {
                transfer = PULSE_POWER;
                state = "step";
            } else if (pulseActive) {
                double pt = t - pulseStart;
                if (pt >= PULSE_SECONDS) {
                    endPulse(t);
                    state = "idle";
                } else {
                    if (pt >= DETECT_START_SECONDS && pt < DETECT_END_SECONDS) {
                        pulsePeak = Math.max(pulsePeak, amps);
                        pulseSum += amps;
                        pulseN++;
                    }
                    pulseFlower |= flowerMoving;
                    transfer = PULSE_POWER;
                    state = "pulse";
                }
            } else if (autoOn && !loaded && t >= nextPulseTime && !flowerMoving) {
                startPulse(t);
                transfer = PULSE_POWER;
                state = "pulse";
            } else {
                state = loaded ? "loaded" : "idle";
            }

            // Idle current, only once the transfer has stopped for a bit and the flower is still
            if (transfer != 0) {
                transferOffSince = t;
            } else if (t - transferOffSince >= IDLE_SETTLE_SECONDS && !flowerMoving) {
                idleAmps = Double.isNaN(idleAmps) ? amps : idleAmps + IDLE_BLEND * (amps - idleAmps);
            }

            if (resendTimer.seconds() >= RESEND_SECONDS) {
                robot.resendShooterOutputs();
                resendTimer.reset();
            }
            robot.setShootFeedPower(transfer);
            robot.setIntakePower(intake);
            robot.setShootRPMRamped(flywheelOn ? FLYWHEEL_RPM : 0);
            double rpm = robot.getShootRPM();

            row.setLength(0);
            appendFixed(row, t, 3).append(',');
            appendFixed(row, dt * 1000, 1).append(',');
            row.append(state).append(',');
            appendFixed(row, transfer, 2).append(',');
            appendFixed(row, intake, 2).append(',');
            row.append(flowerDown ? 1 : 0).append(',').append(flowerMoving ? 1 : 0).append(',');
            appendFixed(row, amps, 3).append(',');
            for (int i = 0; i < hubAmps.length; i++) {
                if (i > 0) {
                    row.append(' ');
                }
                appendFixed(row, hubAmps[i], 3);
            }
            row.append(',');
            appendFixed(row, idleAmps, 3).append(',');
            row.append(pulseCount).append(',');
            appendFixed(row, pulseActive ? t - pulseStart : -1, 3).append(',');
            row.append(loaded ? 1 : 0).append(',').append(autoOn ? 1 : 0).append(',');
            appendFixed(row, rpm, 1).append(',');
            row.append(marker);
            Log.i("TransferLog", row.toString());
            if (fileRows < MAX_FILE_ROWS) {
                file.append(row).append('\n');
                fileRows++;
            }

            telemetry.addData("State", "%s, auto %s, %s", state, autoOn ? "ON" : "off",
                    loaded ? "PRELOADED (LB clears)" : "not preloaded");
            telemetry.addData("Servo current", "%.3f A now, idle %.3f A, free spin peak %.3f mean %.3f A", amps,
                    idleAmps, freeSpinPeak, freeSpinMean);
            if (calibrationLeft > 0) {
                telemetry.addLine("CALIBRATING free spin, keep balls away from the transfer");
            }
            telemetry.addData("Last pulse", lastPulse);
            telemetry.addData("Last feed", lastFeed);
            telemetry.addData("Flywheel", "%s %.1f rpm", flywheelOn ? "on" : "off", rpm);
            telemetry.addData("Flower", "%s%s", flowerDown ? "down" : "up", flowerMoving ? " moving" : "");
            telemetry.addData("Marker", "%d, loop %.1f ms", marker, dt * 1000);
            telemetry.update();
        }

        robot.setShootFeedPower(0);
        robot.setIntakePower(0);
        robot.setShootRPMRamped(0);
        robot.resendShooterOutputs();
        robot.setShootFeedPower(0);
        robot.setIntakePower(0);
        File logFile = AppUtil.getInstance().getSettingsFile("transfer_current_log.csv");
        ReadWriteFile.writeFile(logFile, file.toString());
        Log.i("TransferEvent", "saved " + fileRows + " rows to " + logFile.getAbsolutePath());
    }

    // Servo port current of every hub, amps, returns the total. Each read is its own hub command
    private double readServoAmps() {
        double total = 0;
        for (int i = 0; i < hubAmps.length; i++) {
            try {
                hubAmps[i] = new LynxGetADCCommand(robot.hubs.get(i), LynxGetADCCommand.Channel.SERVO_CURRENT,
                        LynxGetADCCommand.Mode.ENGINEERING).sendReceive().getValue() / 1000.0;
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                hubAmps[i] = Double.NaN;
            } catch (Exception e) {
                hubAmps[i] = Double.NaN;
            }
            if (!Double.isNaN(hubAmps[i])) {
                total += hubAmps[i];
            }
        }
        return total;
    }

    // Next CALIBRATION_PULSES pulses (without the flower moving) set the free spin current
    private void startCalibration() {
        calibrationLeft = Math.max(1, CALIBRATION_PULSES);
        calPeakSum = 0;
        calMeanSum = 0;
        calN = 0;
        loaded = false;
    }

    private void startPulse(double t) {
        pulseActive = true;
        pulseStart = t;
        pulseCount++;
        pulsePeak = 0;
        pulseSum = 0;
        pulseN = 0;
        pulseFlower = t < flowerMoveUntil;
    }

    private void endPulse(double t) {
        pulseActive = false;
        nextPulseTime = pulseStart + PULSE_PERIOD;
        double mean = pulseN > 0 ? pulseSum / pulseN : Double.NaN;
        boolean calibrating = calibrationLeft > 0;
        // The first pulse after play reads ~0 A (run 3: 0.03 A, the servo hadn't moved yet), so it isn't used
        if (calibrating && pulseN > 0 && !pulseFlower && pulseCount > 1) {
            calPeakSum += pulsePeak;
            calMeanSum += mean;
            calN++;
            if (--calibrationLeft == 0) {
                freeSpinPeak = calPeakSum / calN;
                freeSpinMean = calMeanSum / calN;
                Log.i("TransferEvent", String.format(Locale.US, "t=%.3f free spin peak=%.3f mean=%.3f from %d pulses",
                        t, freeSpinPeak, freeSpinMean, calN));
            }
        }
        double over = mean - (Double.isNaN(freeSpinMean) ? 0 : freeSpinMean);
        boolean ball = !calibrating && pulseN > 0 && over > LOADED_AMPS;
        if (ball) {
            loaded = true;
        }
        lastPulse = String.format(Locale.US, "#%d peak %.3f mean %.3f (+%.3f mean over free spin) %s%s", pulseCount,
                pulsePeak, mean, over, calibrating ? "calibrating" : ball ? "BALL" : "empty",
                pulseFlower ? ", flower moved" : "");
        Log.i("TransferPulse", String.format(Locale.US,
                "t=%.3f pulse=%d peak=%.3f mean=%.3f n=%d idle=%.3f free_peak=%.3f free_mean=%.3f over=%.3f ball=%d "
                        + "cal=%d flower=%d marker=%d", t, pulseCount, pulsePeak, mean, pulseN, idleAmps, freeSpinPeak,
                freeSpinMean, over, ball ? 1 : 0, calibrating ? 1 : 0, pulseFlower ? 1 : 0, marker));
    }

    private void cancelPulse(double t, String why) {
        if (pulseActive) {
            pulseActive = false;
            Log.i("TransferEvent", String.format(Locale.US, "t=%.3f pulse %d cut short by %s", t, pulseCount, why));
        }
    }

    // Mean of the last FEED_END_WINDOW of the feed against the idle current
    private void endFeed(double t) {
        feeding = false;
        double sum = 0, peak = 0;
        int n = 0;
        double lastT = feedT[(feedHead - 1 + FEED_RING) % FEED_RING];
        for (int k = 1; k <= feedCount; k++) {
            int i = (feedHead - k + FEED_RING) % FEED_RING;
            if (lastT - feedT[i] > FEED_END_WINDOW) {
                break;
            }
            sum += feedA[i];
            peak = Math.max(peak, feedA[i]);
            n++;
        }
        double mean = n > 0 ? sum / n : Double.NaN;
        double over = mean - (Double.isNaN(freeSpinMean) ? 0 : freeSpinMean);
        boolean ball = n > 0 && !Double.isNaN(freeSpinMean) && over > LOADED_AMPS;
        loaded = ball;
        nextPulseTime = t;
        lastFeed = String.format(Locale.US, "%.2f s, end mean %.3f peak %.3f (+%.3f over free spin) %s", t - feedStart,
                mean, peak, over, ball ? "BALL LEFT" : "empty");
        Log.i("TransferEvent", String.format(Locale.US,
                "t=%.3f feed end length=%.3f end_mean=%.3f end_peak=%.3f n=%d free_mean=%.3f over=%.3f ball=%d marker=%d",
                t, t - feedStart, mean, peak, n, freeSpinMean, over, ball ? 1 : 0, marker));
    }

    private void handleButtons(double t) {
        boolean b = gamepad1.b, lb = gamepad1.left_bumper, up = gamepad1.dpad_up, y = gamepad1.y, x = gamepad1.x,
                right = gamepad1.dpad_right, left = gamepad1.dpad_left;
        if (b && !lastB) {
            autoOn = !autoOn;
            cancelPulse(t, "auto off");
            Log.i("TransferEvent", String.format(Locale.US, "t=%.3f auto %s", t, autoOn ? "on" : "off"));
        }
        if (lb && !lastLB) {
            loaded = false;
            nextPulseTime = t;
            Log.i("TransferEvent", String.format(Locale.US, "t=%.3f preloaded cleared", t));
        }
        if (up && !lastUp) {
            cancelPulse(t, "manual step");
            stepEnd = t + PULSE_SECONDS;
            loaded = true;
            Log.i("TransferEvent", String.format(Locale.US, "t=%.3f manual step", t));
        }
        if (y && !lastY) {
            flowerDown = !flowerDown;
            robot.setFlowerState(flowerDown ? 1 : 0);
            flowerMoveUntil = t + FLOWER_MOVE_SECONDS;
            Log.i("TransferEvent", String.format(Locale.US, "t=%.3f flower %s", t, flowerDown ? "down" : "up"));
        }
        if (x && !lastX) {
            flywheelOn = !flywheelOn;
            Log.i("TransferEvent", String.format(Locale.US, "t=%.3f flywheel %s", t, flywheelOn ? "on" : "off"));
        }
        if (right && !lastRight) {
            marker++;
            Log.i("TransferEvent", String.format(Locale.US, "t=%.3f marker %d", t, marker));
        }
        lastB = b;
        lastLB = lb;
        lastUp = up;
        lastY = y;
        lastX = x;
        lastRight = right;
        if (left && !lastLeft) {
            cancelPulse(t, "calibrate");
            startCalibration();
            nextPulseTime = t;
            Log.i("TransferEvent", String.format(Locale.US, "t=%.3f calibrate free spin again", t));
        }
        lastLeft = left;
    }

    // Fixed decimal number without String.format, this runs every loop
    private static StringBuilder appendFixed(StringBuilder sb, double value, int decimals) {
        if (!Double.isFinite(value)) {
            return sb.append("nan");
        }
        long scale = 1;
        for (int i = 0; i < decimals; i++) {
            scale *= 10;
        }
        long scaled = Math.round(Math.abs(value) * scale);
        if (value < 0 && scaled != 0) {
            sb.append('-');
        }
        sb.append(scaled / scale);
        if (decimals > 0) {
            sb.append('.');
            String frac = Long.toString(scaled % scale);
            for (int i = frac.length(); i < decimals; i++) {
                sb.append('0');
            }
            sb.append(frac);
        }
        return sb;
    }
}
