package org.firstinspires.ftc.teamcode.Shooter;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

// Counts balls shot from the flywheel: each ball pulls the RPM well below the target and makes the motor draw more
// current to get back up. Tuned from BallCountDataTest on 2026-11-27: 40 of 40 balls counted, no false counts.
// Real shots dipped 13-33 RPM and drew 1.7-2.8 A, with no ball the RPM moved up to about 10 under and stayed under 1 A
public class ShotCounter {
    // ---------------- Tuning ----------------
    // RPM below the target that starts a possible ball. Lower it if balls are missed, raise it if noise counts.
    // RPM reads in steps of about 3.1, so keep it well above that
    public static double DIP_RPM = 12;
    // RPM has to come back to within this of the target before the next ball can count, keep it below DIP_RPM
    public static double RECOVER_RPM = 6;
    // Shortest time between two counted balls, seconds, so one ball can't count twice
    public static double MIN_SHOT_GAP = 0.15;
    // A dip only counts if the flywheel current reaches this within CONFIRM_TIME, amps. Noise dips stay under 1 A.
    // Only used when the counter has the motor
    public static boolean USE_CURRENT = true;
    public static double CONFIRM_AMPS = 1.4;
    public static double CONFIRM_TIME = 0.3;
    // A ball drops the RPM fast (about 16 RPM in 25 ms). The dip only counts if the RPM was within RECOVER_RPM of the
    // target this recently, seconds, so a slow sag (the controller undershooting) isn't a ball. Kept all 40 of 40
    public static double MAX_DROP_TIME = 0.15;
    // Dips are measured from the target smoothed over this many seconds. Teleop's target can jump 6-10 RPM in one
    // loop, and a jump up looked like a dip (FlywheelControlTest counted one with no balls). 0.2 s still counts 40 of 40
    public static double TARGET_SMOOTHING_TIME = 0.2;
    // For the logs: the RPM before a ball is the mean of the near-target readings this many seconds before the dip.
    // One reading is in 3.1 RPM steps, a mean of a few lands between them
    public static double PRE_DIP_AVERAGE_TIME = 0.1;
    // For the logs: the hub's velocity is a mean over about the last 50 ms, so a dip shows about this late, seconds.
    // Estimated from the reading's steps, not measured
    public static double VELOCITY_LAG = 0.025;
    // ----------------------------------------

    // Last readings, for the log values of a counted ball (64 = 0.3-0.6 s at 5-10 ms loops)
    private static final int SAMPLES = 64;
    private final double[] sampleTime = new double[SAMPLES], sampleRpm = new double[SAMPLES],
            sampleTarget = new double[SAMPLES], sampleAngle = new double[SAMPLES];
    private int sampleCount = 0;
    // Log values of the last counted ball, NaN before the first
    private double shotPreRpm = Double.NaN, shotPreTarget = Double.NaN, shotDipTime = Double.NaN,
            shotAngle = Double.NaN;

    // Null = count on the RPM dip alone
    private final DcMotorEx motor;
    private int shots = 0;
    // RPM is near the target, so the next dip counts
    private boolean armed = false;
    private double lastShotTime = Double.NEGATIVE_INFINITY;
    // Time the current dip started, -1 when not waiting for the current
    private double dipStart = -1;
    private double lastAmps = 0;
    // Last time the RPM was within RECOVER_RPM of the target
    private double lastNearTime = Double.NEGATIVE_INFINITY;
    private double smoothTarget = Double.NaN;
    private double lastTime = Double.NaN;
    // Dips that didn't count, for the teleop log: RPM sagged slowly (not near the target within MAX_DROP_TIME), or the
    // current never reached CONFIRM_AMPS. maxDipAmps is the highest current read in a dip that didn't count
    private int slowSags = 0, lowAmpDips = 0;
    private double maxDipAmps = 0;

    public ShotCounter() {
        this(null);
    }

    // Current reads are their own hub command, so they are only read during a dip
    public ShotCounter(DcMotorEx flywheel) {
        motor = flywheel;
    }

    public void reset() {
        shots = 0;
        armed = false;
        dipStart = -1;
        lastShotTime = Double.NEGATIVE_INFINITY;
        smoothTarget = Double.NaN;
        lastTime = Double.NaN;
        sampleCount = 0;
        shotPreRpm = shotPreTarget = shotDipTime = shotAngle = Double.NaN;
    }

    // Call every loop while feeding. atSpeed false (still spinning up) never counts a ball
    public void update(double rpm, double rawTargetRPM, double time, boolean atSpeed) {
        update(rpm, rawTargetRPM, time, atSpeed, Double.NaN);
    }

    // angle = any angle to log at the ball's dip start (e.g. aim error, deg), NaN for none
    public void update(double rpm, double rawTargetRPM, double time, boolean atSpeed, double angle) {
        int k = sampleCount % SAMPLES;
        sampleTime[k] = time;
        sampleRpm[k] = rpm;
        sampleTarget[k] = rawTargetRPM;
        sampleAngle[k] = angle;
        sampleCount++;
        if (Double.isNaN(smoothTarget) || rawTargetRPM <= 0 || TARGET_SMOOTHING_TIME <= 0) {
            smoothTarget = rawTargetRPM;
        } else {
            double dt = Math.max(0, time - lastTime);
            smoothTarget += (1 - Math.exp(-dt / TARGET_SMOOTHING_TIME)) * (rawTargetRPM - smoothTarget);
        }
        lastTime = time;
        double targetRPM = smoothTarget;
        // While the target falls fast the flywheel slowing down to it looks like a dip. StrafeShootTest 2026-11-30
        // (target 234 to 186 in 0.1 s) counted a ball there that never left, so the test stopped before the last ball
        boolean targetFalling = rawTargetRPM < smoothTarget - DIP_RPM;
        if (!atSpeed || targetRPM <= 0 || targetFalling) {
            armed = false;
            dipStart = -1;
            return;
        }
        if (rpm >= targetRPM - RECOVER_RPM) {
            lastNearTime = time;
        }
        if (dipStart >= 0) {
            if (confirmed()) {
                countShot(time);
            } else if (time - dipStart > CONFIRM_TIME) {
                // Just noise
                dipStart = -1;
                lowAmpDips++;
                maxDipAmps = Math.max(maxDipAmps, lastAmps);
            }
            return;
        }
        if (!armed) {
            if (rpm >= targetRPM - RECOVER_RPM && time - lastShotTime >= MIN_SHOT_GAP) {
                armed = true;
            }
            return;
        }
        if (rpm < targetRPM - DIP_RPM) {
            armed = false;
            if (time - lastNearTime > MAX_DROP_TIME) {
                // Sagged slowly, not a ball
                slowSags++;
                return;
            }
            dipStart = time;
            if (confirmed()) {
                countShot(time);
            }
        }
    }

    private void countShot(double time) {
        shots++;
        lastShotTime = time;
        dipStart = -1;
        takeShotSamples();
    }

    // From the saved readings: the last one within RECOVER_RPM of the target before the dip, the mean of the near
    // ones up to PRE_DIP_AVERAGE_TIME before it, and the dip start = halfway to the next reading less VELOCITY_LAG
    private void takeShotSamples() {
        int newest = sampleCount - 1;
        int oldest = Math.max(0, sampleCount - SAMPLES);
        int last = newest;
        while (last >= oldest && sampleRpm[last % SAMPLES] < sampleTarget[last % SAMPLES] - RECOVER_RPM) {
            last--;
        }
        if (last < oldest) {
            shotPreRpm = shotPreTarget = shotDipTime = shotAngle = Double.NaN;
            return;
        }
        double lastTimeNear = sampleTime[last % SAMPLES];
        double sumRpm = 0, sumTarget = 0;
        int n = 0;
        for (int i = last; i >= oldest && lastTimeNear - sampleTime[i % SAMPLES] <= PRE_DIP_AVERAGE_TIME; i--) {
            int j = i % SAMPLES;
            if (sampleRpm[j] >= sampleTarget[j] - RECOVER_RPM) {
                sumRpm += sampleRpm[j];
                sumTarget += sampleTarget[j];
                n++;
            }
        }
        shotPreRpm = sumRpm / n;
        shotPreTarget = sumTarget / n;
        double after = last < newest ? sampleTime[(last + 1) % SAMPLES] : lastTimeNear;
        shotDipTime = (lastTimeNear + after) / 2 - VELOCITY_LAG;
        shotAngle = angleAt(shotDipTime, oldest, newest);
    }

    // The saved angle at time t, straight line between the readings around it
    private double angleAt(double t, int oldest, int newest) {
        for (int i = newest; i > oldest; i--) {
            int a = (i - 1) % SAMPLES, b = i % SAMPLES;
            if (sampleTime[a] <= t) {
                double span = sampleTime[b] - sampleTime[a];
                double f = span > 0 ? Math.min(1, (t - sampleTime[a]) / span) : 0;
                return sampleAngle[a] + f * (sampleAngle[b] - sampleAngle[a]);
            }
        }
        return sampleAngle[oldest % SAMPLES];
    }

    // For the logs: the saved readings from the last `seconds` up to the newest, oldest first, as
    // "<seconds before the newest>:<rpm>" separated by spaces (no commas, so it fits in one CSV field)
    public String recentReadings(double seconds) {
        StringBuilder b = new StringBuilder();
        int newest = sampleCount - 1;
        if (newest < 0) {
            return "";
        }
        double tNewest = sampleTime[newest % SAMPLES];
        int first = newest;
        while (first > Math.max(0, sampleCount - SAMPLES) && tNewest - sampleTime[(first - 1) % SAMPLES] <= seconds) {
            first--;
        }
        for (int i = first; i <= newest; i++) {
            int j = i % SAMPLES;
            if (b.length() > 0) {
                b.append(' ');
            }
            b.append(String.format(java.util.Locale.US, "%.3f:%.1f", tNewest - sampleTime[j], sampleRpm[j]));
        }
        return b.toString();
    }

    // Last counted ball: mean RPM and target just before its dip, NaN before the first ball
    public double getShotPreRpm() {
        return shotPreRpm;
    }

    public double getShotPreTarget() {
        return shotPreTarget;
    }

    // Estimated time the ball hit the flywheel, same clock as update()
    public double getShotDipTime() {
        return shotDipTime;
    }

    // The angle passed to update() at getShotDipTime(), NaN if none was passed
    public double getShotAngle() {
        return shotAngle;
    }

    private boolean confirmed() {
        if (motor == null || !USE_CURRENT) {
            return true;
        }
        lastAmps = motor.getCurrent(CurrentUnit.AMPS);
        return lastAmps >= CONFIRM_AMPS;
    }

    public int getShots() {
        return shots;
    }

    // {slow sags, dips under CONFIRM_AMPS, highest amps in those} since the last call, then starts over
    public void takeRejected(double[] out) {
        out[0] = slowSags;
        out[1] = lowAmpDips;
        out[2] = maxDipAmps;
        slowSags = lowAmpDips = 0;
        maxDipAmps = 0;
    }

    // Last flywheel current read during a dip, amps
    public double getLastAmps() {
        return lastAmps;
    }
}
