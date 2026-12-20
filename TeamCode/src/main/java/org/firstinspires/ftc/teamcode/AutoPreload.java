package org.firstinspires.ftc.teamcode;

import android.util.Log;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.commands.core.LynxGetADCCommand;

import org.firstinspires.ftc.teamcode.ButtonMaps.WorkingBotButtonMap;

import java.util.List;
import java.util.Locale;

// Teleop auto preload from the transfer servo's current (TransferCurrentTest, 2026-12-19 run 3: 3 of 3 balls).
// Every PERIOD the transfer pulses for PULSE_SECONDS. A pulse whose mean current over DETECT_START..DETECT_END is over
// BALL_AMPS squeezed a ball: preloaded, no more pulses until the transfer feeds again.
// When a feed (shooting, g2 y) ends, its last FEED_END_WINDOW decides: a ball still under the wheel = preloaded,
// empty = pulse again. A reverse (g2 a) = pulse again.
// Current = the servo port total of every hub, read only while the transfer spins forward (every FEED_READ_EVERY
// loops while feeding). No pulse while the flower is down or within FLOWER_SETTLE_SECONDS of it moving
public class AutoPreload {
    // ---------------- Tuning ----------------
    public static boolean START_ON = true;
    public static double PERIOD = 2.0;
    // As tested: 2.5x the g2 y preload step
    public static double PULSE_SECONDS = 2.5 * WorkingBotButtonMap.TRANSFER_STEP_SECONDS;
    // Spin-up spike until ~0.15 s, a ball 1-2 A at 0.15-0.30 s
    public static double DETECT_START = 0.15;
    public static double DETECT_END = 0.35;
    // Window mean, amps. Test: ball 0.68-1.55, empty 0.04-0.44 (flower up)
    public static double BALL_AMPS = 0.55;
    // Feed end check: the last this many seconds, only reads at least DETECT_START into the feed. A feed shorter than
    // that (a g2 y step, an RB tap) counts as preloaded
    public static boolean FEED_END_CHECK = true;
    public static double FEED_END_WINDOW = 0.1;
    public static int FEED_READ_EVERY = 3;
    public static double FLOWER_SETTLE_SECONDS = 0.4;
    // ----------------------------------------

    private static final int RING = 32;

    private final List<LynxModule> hubs;
    private boolean on = START_ON;
    private boolean loaded = false;
    private boolean pulsing = false;
    private double pulseStart, nextPulse = 0;
    private double windowSum;
    private int windowN;
    private boolean feeding = false;
    private double feedStart;
    private int feedLoop = 0;
    private final double[] ringT = new double[RING], ringA = new double[RING];
    private int ringHead = 0, ringCount = 0;
    private boolean flowerLast = false;
    private double flowerChangedAt = Double.NEGATIVE_INFINITY;
    private String last = "none yet";
    // Hub with the transfer servo (highest current in the first pulse), -1 = not known yet: reads every hub
    private int transferHub = -1;
    private double[] hubSums;
    private int pulses = 0, balls = 0;

    public AutoPreload(Robot robot) {
        hubs = robot.hubs;
        hubSums = new double[hubs.size()];
    }

    public void setOn(boolean enable, double now) {
        if (enable == on) {
            return;
        }
        on = enable;
        pulsing = false;
        if (enable) {
            // Not known what's under the wheel: pulse soon
            loaded = false;
            nextPulse = now;
        }
        Log.i("AutoPreload", String.format(Locale.US, "t=%.3f %s", now, enable ? "on" : "off"));
    }

    public boolean isOn() {
        return on;
    }

    // Every loop with the transfer power the teleop wants (0 = free) and the flower (true = down). Returns the
    // transfer power to send
    public double update(double transfer, boolean flowerDown, double now) {
        if (flowerDown != flowerLast) {
            flowerChangedAt = now;
            flowerLast = flowerDown;
        }
        if (!on) {
            feeding = false;
            return transfer;
        }
        if (transfer < 0) {
            pulsing = false;
            feeding = false;
            loaded = false;
            nextPulse = now + PULSE_SECONDS;
            return transfer;
        }
        if (transfer > 0) {
            pulsing = false;
            if (!feeding) {
                feeding = true;
                feedStart = now;
                feedLoop = 0;
                ringCount = 0;
            }
            if (FEED_END_CHECK && now - feedStart >= DETECT_START && feedLoop++ % Math.max(1, FEED_READ_EVERY) == 0) {
                ringT[ringHead] = now;
                ringA[ringHead] = readAmps();
                ringHead = (ringHead + 1) % RING;
                ringCount = Math.min(RING, ringCount + 1);
            }
            return transfer;
        }
        if (feeding) {
            endFeed(now);
        }
        boolean flowerOk = !flowerDown && now - flowerChangedAt >= FLOWER_SETTLE_SECONDS;
        if (pulsing) {
            double t = now - pulseStart;
            if (!flowerOk) {
                // Cut short, decides nothing
                pulsing = false;
                nextPulse = now + PERIOD;
                return 0;
            }
            if (t >= PULSE_SECONDS) {
                endPulse(now);
                return 0;
            }
            if (t >= DETECT_START && t < DETECT_END) {
                windowSum += readAmps();
                windowN++;
            }
            return WorkingBotButtonMap.SHOOT_TRANSFER_POWER;
        }
        if (!loaded && flowerOk && now >= nextPulse) {
            pulsing = true;
            pulseStart = now;
            windowSum = 0;
            windowN = 0;
            pulses++;
            return WorkingBotButtonMap.SHOOT_TRANSFER_POWER;
        }
        return 0;
    }

    private void endPulse(double now) {
        pulsing = false;
        nextPulse = pulseStart + PERIOD;
        double mean = windowN > 0 ? windowSum / windowN : Double.NaN;
        boolean ball = windowN > 0 && mean > BALL_AMPS;
        if (transferHub < 0 && windowN > 0) {
            int best = 0;
            for (int i = 1; i < hubSums.length; i++) {
                if (hubSums[i] > hubSums[best]) {
                    best = i;
                }
            }
            transferHub = best;
            Log.i("AutoPreload", "transfer servo current on hub " + best);
        }
        if (ball) {
            loaded = true;
            balls++;
        }
        last = String.format(Locale.US, "pulse %.2f A, %s", mean, ball ? "ball" : "empty");
        Log.i("AutoPreload", String.format(Locale.US, "t=%.3f pulse=%d mean=%.3f n=%d ball=%d", now, pulses, mean,
                windowN, ball ? 1 : 0));
    }

    private void endFeed(double now) {
        feeding = false;
        double length = now - feedStart;
        double sum = 0;
        int n = 0;
        if (ringCount > 0) {
            double lastT = ringT[(ringHead - 1 + RING) % RING];
            for (int k = 1; k <= ringCount; k++) {
                int i = (ringHead - k + RING) % RING;
                if (lastT - ringT[i] > FEED_END_WINDOW) {
                    break;
                }
                sum += ringA[i];
                n++;
            }
        }
        double mean = n > 0 ? sum / n : Double.NaN;
        // Too short to read past the spin-up (or the check is off): a step or a tap moved a ball up, call it preloaded
        boolean ball = n == 0 || mean > BALL_AMPS;
        if (!FEED_END_CHECK) {
            ball = length < DETECT_START + FEED_END_WINDOW;
        }
        loaded = ball;
        nextPulse = now;
        last = String.format(Locale.US, "feed end %.2f s %s, %s", length,
                n > 0 ? String.format(Locale.US, "%.2f A", mean) : "(short)", ball ? "ball left" : "empty");
        Log.i("AutoPreload", String.format(Locale.US, "t=%.3f feed_end length=%.3f mean=%.3f n=%d ball=%d", now,
                length, mean, n, ball ? 1 : 0));
    }

    // Servo port current, amps: the transfer's hub once known, until then every hub (each read ~2 ms)
    private double readAmps() {
        double total = 0;
        for (int i = 0; i < hubs.size(); i++) {
            if (transferHub >= 0 && i != transferHub) {
                continue;
            }
            try {
                double a = new LynxGetADCCommand(hubs.get(i), LynxGetADCCommand.Channel.SERVO_CURRENT,
                        LynxGetADCCommand.Mode.ENGINEERING).sendReceive().getValue() / 1000.0;
                total += a;
                hubSums[i] += a;
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            } catch (Exception e) {
                // Skipped this read
            }
        }
        return total;
    }

    public String describe() {
        if (!on) {
            return "OFF (g2 right stick left = on)";
        }
        String state = pulsing ? "pulsing" : loaded ? "preloaded" : "waiting for a ball";
        return String.format(Locale.US, "%s, %d of %d pulses found a ball, last %s (g2 right stick right = off)",
                state, balls, pulses, last);
    }
}
