package org.firstinspires.ftc.teamcode.Shooter;

import java.util.function.Supplier;

// Second set of shot settings, fitted to the 2026-12-14 RpmSweepShootTest video (IMG_0273): 59 balls at 180-250 RPM
// filmed side on against the whiteboard grid (1 m line, 10 cm dots), tracked frame by frame and fitted with the same
// flight model as ShotClearanceModel. The older settings stay as they are in ShotClearanceModel / ShotCalculator.
// Each op mode picks one at init with apply() (CaydenButtonMap.USE_SWEEP_SHOT_CONFIG, USE_BY_DEFAULT for the rest).
// Chosen in code only, never changed during a match
public final class SweepShotConfig {
    // Op modes that don't choose (other teleops, every auto) use this
    public static final boolean USE_BY_DEFAULT = false;

    // ---------------- Ball flight (video fit) ----------------
    // Ball speed per RPM, in/s. Fit: 1.197 * rpm - 2.9 in/s, ball-to-ball spread 1.4%; the offset is within noise, so
    // proportional. Same as the old 1.150 within 3%
    public static final double BALL_SPEED_PER_RPM = 1.184;
    // Steeper than the old 72: 77.4 deg, ball-to-ball spread +-2.4 deg (the main cause of shot spread)
    public static final double LAUNCH_ANGLE_DEG = 77.4;
    // Drag, 1/in: about twice the old 0.00037
    public static final double DRAG = 0.000784;
    // Spin force, 1/in. Negative = pushes the ball down across its path (the old model had 0.0008 up). Without it the
    // fit was 36% worse. A ball with holes can curve the opposite way to a smooth one
    public static final double LIFT = -0.00166;
    // Opening as in the field CAD: the old model's lip raised 3.5 in made up for the old flight shape. With the measured
    // flight the CAD lip matched the tagged field shots best (raising it again made far shots worse)
    public static final double[] OPENING_V = {44.44, 36.67, 36.67, 44.44, 50.84};

    // ---------------- RPM ----------------
    // Tested table replaced with the new model's standing RPM (shooter distance, inches); used as the model's starting
    // guess, past the model table's ends and for the plain aim's flight time
    public static final double[] RPM_TABLE_DISTANCE = {29, 34, 39, 44, 54, 64, 74, 84};
    public static final double[] RPM_TABLE_RPM = {185.3, 180.8, 183.7, 188.4, 199.5, 211.2, 222.5, 233.6};
    // Close range: shots that went in up to 45 in sat near the top of the model's window (tags 12-04 to 12-12) and the
    // driver saw 45 in going a little short with the older settings (2026-12-14), so it was +6 RPM to 38 in, fading to 0
    // at 58 in. 2026-12-14 Cayden teleop with that (driver): 35-42 in went in 1-2 in high, so about 2.5 RPM less
    // (HitChanceAim also adds ~1 there now); the far corners (~78 in, 55-58 deg off) mostly hit the middle of the lip and
    // fell out at the model's RPM (flywheel on target), so +3 past 76 in.
    // 2026-12-18 Cayden teleop (driver, no tags): mid range went ~1.5 in long with the flywheel on target, so -1.8 at
    // 52-60 in (~0.85 in of landing per RPM there), -0.6 at 45 and 68
    public static final double[] RPM_TRIM_DISTANCE = {25, 38, 45, 52, 60, 68, 76, 140};
    public static final double[] RPM_TRIM = {2.5, 2.5, 1.4, -0.8, -0.8, 1.4, 3, 3};

    // Aim for the highest hit chance (HitChanceAim) instead of the center of the window, with these settings only
    public static final boolean USE_HIT_CHANCE_AIM = true;

    // The older values, read once before anything changes them
    private static final double OLD_MODEL_SPEED = ShotClearanceModel.BALL_SPEED_PER_RPM;
    private static final double OLD_MODEL_ANGLE = ShotClearanceModel.LAUNCH_ANGLE_DEG;
    private static final double OLD_DRAG = ShotClearanceModel.DRAG;
    private static final double OLD_LIFT = ShotClearanceModel.LIFT;
    private static final double[] OLD_OPENING_V = ShotClearanceModel.OPENING_V.clone();
    private static final double OLD_CALC_SPEED = ShotCalculator.BALL_SPEED_PER_RPM;
    private static final double OLD_CALC_ANGLE = ShotCalculator.LAUNCH_ANGLE_DEG;
    private static final double[] OLD_TABLE_DISTANCE = ShotCalculator.RPM_TABLE_DISTANCE.clone();
    private static final double[] OLD_TABLE_RPM = ShotCalculator.RPM_TABLE_RPM.clone();
    private static final double[] OLD_TRIM_DISTANCE = ShotCalculator.RPM_TRIM_DISTANCE.clone();
    private static final double[] OLD_TRIM = ShotCalculator.RPM_TRIM.clone();

    private static boolean active = false;

    private SweepShotConfig() {
    }

    // Puts in the sweep settings (true) or the older ones (false). Call at init, before loadOrBuildModelTable()
    public static synchronized void apply(boolean sweep) {
        ShotClearanceModel.BALL_SPEED_PER_RPM = sweep ? BALL_SPEED_PER_RPM : OLD_MODEL_SPEED;
        ShotClearanceModel.LAUNCH_ANGLE_DEG = sweep ? LAUNCH_ANGLE_DEG : OLD_MODEL_ANGLE;
        ShotClearanceModel.DRAG = sweep ? DRAG : OLD_DRAG;
        ShotClearanceModel.LIFT = sweep ? LIFT : OLD_LIFT;
        ShotClearanceModel.OPENING_V = (sweep ? OPENING_V : OLD_OPENING_V).clone();
        ShotCalculator.BALL_SPEED_PER_RPM = sweep ? BALL_SPEED_PER_RPM : OLD_CALC_SPEED;
        ShotCalculator.LAUNCH_ANGLE_DEG = sweep ? LAUNCH_ANGLE_DEG : OLD_CALC_ANGLE;
        ShotCalculator.RPM_TABLE_DISTANCE = (sweep ? RPM_TABLE_DISTANCE : OLD_TABLE_DISTANCE).clone();
        ShotCalculator.RPM_TABLE_RPM = (sweep ? RPM_TABLE_RPM : OLD_TABLE_RPM).clone();
        ShotCalculator.RPM_TRIM_DISTANCE = (sweep ? RPM_TRIM_DISTANCE : OLD_TRIM_DISTANCE).clone();
        ShotCalculator.RPM_TRIM = (sweep ? RPM_TRIM : OLD_TRIM).clone();
        if (sweep != active) {
            // The model table and the model's last answer belong to the other settings
            ShotCalculator.forgetModelTable();
            ShotClearanceModel.forget();
        }
        active = sweep;
        HitChanceAim.enable(sweep && USE_HIT_CHANCE_AIM);
    }

    public static synchronized boolean isActive() {
        return active;
    }

    // Runs work with the default settings, then puts back the ones in use. For values worked out when a class loads
    // (BackSide aim and RPM), which can happen after another op mode picked the sweep settings
    public static synchronized <T> T withDefault(Supplier<T> work) {
        boolean was = active;
        apply(USE_BY_DEFAULT);
        try {
            return work.get();
        } finally {
            apply(was);
        }
    }
}
