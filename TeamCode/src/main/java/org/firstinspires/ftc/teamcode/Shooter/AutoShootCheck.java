package org.firstinspires.ftc.teamcode.Shooter;

// Decides if a ball fed now goes in. Teleop's auto shoot (WorkingBotButtonMap) and the auto volleys both use it
public class AutoShootCheck {
    // Simulates a ball fed now (ShotClearanceModel, the flywheel's measured RPM and the robot's heading and speed) and
    // feeds when its gap to the opening's closest edge is at least the model's best gap minus BELOW_BEST, but never
    // needs less than MIN_GAP or more than GOOD_GAP.
    // Near the best, the gap drops about 0.65 in per RPM off and 0.1-0.9 in per degree off (model, 2026-12-02), so
    // 2.5 in is about +-3 RPM on a 4.5 in shot. 0.75 is a little over the model's 0.6 in rms fit to watched shots
    public static boolean SIMULATE = true;
    public static double MIN_GAP = 0.75;
    public static double BELOW_BEST = 1.5;
    public static double GOOD_GAP = 2.5;
    // The simulated ball uses the RPM when it leaves (rpmLeadTime from now): the flywheel control
    // pulls the RPM back to its target about like exp(-t / this), seconds. 0 = the RPM measured now.
    // Logs from 2026-11-27 (20 balls) and 2026-11-30 (strafe run 3), RPM 0.15 s later while > 6 RPM off target:
    // RPM now 17 / 23 RPM rms off, the target 3.7 / 7.2, this at 0.06 s 3.7 / 7.5. Following the slope was worse
    // than RPM now (the reading steps 3.1 RPM). Kept a little above 0 so a flywheel that can't get there still shows
    // 2026-12-07: 0.06 -> 0.093, so 20% of the RPM now's error is kept at release (was 8%): teleop fed a ball under
    // and one on the top rim, so trust the RPM measured now more
    public static double RPM_RECOVERY_TIME = 0.093;
    // Most RPM the predicted release RPM may differ from the RPM measured now.
    // 2026-12-08: 5 -> 18. Teleop logs 12-04 to 12-07, 6-40 RPM under target: the flywheel gained median 14 RPM in
    // 0.15 s (p90 22). The release RPM guess was 8 RPM low on average with 5 (rms 11.0) and is unbiased with 18 (rms 6.8)
    // 2026-12-11: now per second of lead (120 x 0.15 s = the old 18), teleop's 0.3 s lead gets 36. With 18 the guess
    // after a 20-35 RPM dip was ~11 RPM under what the flywheel really had 0.3 s later (12-11 logs, unbiased with 36),
    // so the transfer stopped on ~25% of the loops right after each ball
    public static double MAX_RELEASE_RPM_RATE = 120;
    // Without the simulation (turned off, or no model this loop): aimed within this many degrees and the flywheel
    // within this many RPM of its target
    public static double AIM_TOLERANCE_DEG = 2;
    public static double RPM_TOLERANCE = 3;
    // True = no feed while the clearance model says there is no shot from here. False = the old check feeds the
    // plain aim anyway
    public static boolean BLOCK_NO_SHOT = true;
    // Rest of a volley (inVolley): feeds while the simulated ball misses by less than this, inches (negative = a miss).
    // 2026-12-14 Cayden teleop: far volleys stopped 2-8 times between balls with the gap at -1.4 to +0.6 against
    // ~1.0 needed (aim 0.5-2 deg off, RPM on target). Each ball's own scatter (launch angle sd 2.4 deg) is ~4 in at
    // 70-80 in, so waiting for those loops gained little. Still stops in a flywheel dip (-4 in and worse)
    public static double VOLLEY_NEEDED_GAP = -1.5;
    // With HitChanceAim on, a volley's first ball never needs more than the aim's own gap minus this, inches
    public static double HIT_CHANCE_BELOW_BEST = 0.4;

    // Seconds ahead the release RPM is predicted, NaN = ShotCalculator.RELEASE_DELAY. Only the RPM: the aim and
    // position are always checked at RELEASE_DELAY, so the robot has to be aimed when it feeds. Per check, not a
    // setting: teleop sets its own (WorkingBotButtonMap.FEED_LEAD_TIME), the autos keep the default
    public double rpmLeadTime = Double.NaN;
    // A ball of this volley already left: VOLLEY_NEEDED_GAP is enough. Per check, set by Cayden teleop
    public boolean inVolley = false;

    // Last check's simulated gap for a ball fed now and the gap it needs, inches. NaN when not simulated
    public double simGap = Double.NaN, neededGap = Double.NaN;
    // RPM the simulated ball used (predicted for when it leaves), NaN when not simulated
    public double releaseRPM = Double.NaN;
    // Last check found no shot from here at all
    public boolean noShotBlocked = false;

    // shot: this loop's ShotCalculator.solve(). modelRPM: the flywheel follows the model's RPM, so its verdict counts.
    // Pose and speed are Pedro inches, radians, in/s, rad/s. headingError: aim heading minus robot heading, radians
    public boolean isReady(ShotCalculator.Shot shot, boolean modelRPM, double x, double y, double heading,
                           double vx, double vy, double ax, double ay, double omega, boolean red,
                           double rpm, double targetRPM, boolean ramping, double headingError) {
        simGap = Double.NaN;
        neededGap = Double.NaN;
        releaseRPM = Double.NaN;
        noShotBlocked = false;
        // A held heading is the model's last shot, not one it found from here, so it doesn't shoot on its own
        if (shot == null || !shot.valid || shot.modelHeld || ramping) {
            return false;
        }
        // The model ran and found no shot from here (its gap is set, but it isn't its answer): the plain aim it falls
        // back to misses, so the old 2 deg / 3 RPM check below must not feed it. Without the model this loop (table
        // building) the old check is used
        noShotBlocked = BLOCK_NO_SHOT && modelRPM && !shot.fromModel && Double.isFinite(shot.clearance);
        if (noShotBlocked) {
            return false;
        }
        // The model's best gap, only with the clearance model's answer this loop (or the reused one)
        if (SIMULATE && modelRPM && shot.fromModel && Double.isFinite(x) && Double.isFinite(shot.clearance)) {
            double delay = Double.isFinite(rpmLeadTime) ? rpmLeadTime : ShotCalculator.RELEASE_DELAY;
            double tau = RPM_RECOVERY_TIME;
            releaseRPM = tau > 0
                    ? targetRPM + (rpm - targetRPM) * Math.exp(-delay / tau) : rpm;
            double maxChange = Math.max(0, MAX_RELEASE_RPM_RATE * delay);
            releaseRPM = Math.max(rpm - maxChange, Math.min(rpm + maxChange, releaseRPM));
            // The flywheel follows the target with the moving cut taken off, the model's ball needs it back
            simGap = ShotCalculator.checkClearance(x, y, heading, vx, vy, ax, ay, omega, red,
                    releaseRPM + shot.movingRpmCut);
            if (Double.isFinite(simGap)) {
                neededGap = Math.max(MIN_GAP, Math.min(GOOD_GAP, shot.clearance - BELOW_BEST));
                if (HitChanceAim.isOn()) {
                    // That aim can sit closer to an edge than MIN_GAP: never ask for more than it has, less a bit
                    neededGap = Math.min(neededGap, shot.clearance - HIT_CHANCE_BELOW_BEST);
                }
                if (inVolley) {
                    neededGap = Math.min(neededGap, VOLLEY_NEEDED_GAP);
                }
                return simGap >= neededGap;
            }
        }
        if (Math.abs(headingError) > Math.toRadians(AIM_TOLERANCE_DEG)) {
            return false;
        }
        return Math.abs(rpm - targetRPM) <= RPM_TOLERANCE;
    }
}
