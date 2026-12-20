package org.firstinspires.ftc.teamcode.ButtonMaps;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.Shooter.SweepShotConfig;
import org.firstinspires.ftc.teamcode.Autonomous.SimpleParkBase;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Limelight.Limelight;
import org.firstinspires.ftc.teamcode.Limelight.LimelightBlue;
import org.firstinspires.ftc.teamcode.Limelight.calculatePosition;
import org.firstinspires.ftc.teamcode.Localization.KalmanPositionFilter;
import org.firstinspires.ftc.teamcode.Localization.SlipDetector;
import org.firstinspires.ftc.teamcode.Localization.HubTilt;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.MotorPowers;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.BallCounter;
import org.firstinspires.ftc.teamcode.Shooter.AutoShootCheck;
import org.firstinspires.ftc.teamcode.Shooter.ShotCalculator;
import org.firstinspires.ftc.teamcode.Shooter.ShotCounter;
import org.firstinspires.ftc.teamcode.TeleOp.TeleOpData;

import java.util.Locale;

// Gamepad 1: drive, hold RT to aim at our HIVE, hold LT to strafe along the shooting line while aiming,
//            B = turn the strafe around, left bumper = turn the intake to face the nearest flower when not aiming (it
//            doesn't run the transfer), hold right bumper = turn the intake or its back toward the way it drives
//            (whichever is closer; x toggles intake only), back = make the current facing forward. No dpad driving. Auto shoot mode (the
//            default): while RT or LT is held it also shoots by itself once a simulated ball fed now goes in with room
// Gamepad 2: right trigger intake (1.0, 0.6 while g1 RT / LT is held), left trigger reverse (-1.0).
//            While the transfer spins the intake runs 1.0 by itself (RT doesn't change it), LT = stop.
//            Right bumper = shoot (transfer, full power, also past g1's 4 balls per press; does nothing over 20 deg off
//            the shot unless back was pressed in the last 30 s), hold left bumper = stop shooting,
//            hold a = transfer and intake backwards, hold x flower, b = switch the auto park spot (ParkButtonMap and
//            Cayden teleop, nothing in the others), back = relocalize from the Limelight,
//            right stick up / right / left / down = flywheel preset RPM until g1 aims (aiming always uses the
//            automatic RPM, then back to the smart RPM, see SMART_RPM_), y = turn the transfer about a
//            quarter turn (moves the balls up), left stick click = ball count 0.
//            Non-match teleops: dpad = a shot tag's direction, then x / y / b / a = how far off (instead of the above),
//            left stick all the way left = the ball went in
public class         WorkingBotButtonMap extends PinpointBM {
    // ---------------- Tuning: turning to aim ----------------
    // Turn power per radian of aim error. Higher = snappier aim, too high wobbles around the target
    // 2026-12-08: 1.2 -> 1.5. Teleop logs 12-04 to 12-07 standing still: almost no overshoot, but 5-10 deg took 0.52 s
    // to get within 3 deg (about 0.15 power at 7 deg)
    public static double ROTATE_KP = 1.5;
    // Turn power per rad/s the robot turns slower than the aim heading moves, slows the turn before it gets there so
    // it doesn't swing past. Raise it if the aim still overshoots, then raise ROTATE_KP for a faster aim. 0 turns it off
    public static double ROTATE_KD = 0.1;
    // Turn power per rad/s the aim heading moves while driving, so the aim keeps up instead of trailing behind.
    // Raise it if "aim err" stays on one side while strafing, lower it if the robot turns ahead of the aim. 0 turns it off
    public static double ROTATE_KF = 0.15;
    // 2026-12-08: 0.7 -> 1.0, aim was a median 31 deg off at the RT press and 30-60 deg took 0.86 s to get within 3 deg
    public static double ROTATE_MAX_POWER = 1.0;
    // Left stick drive power x this, capped at 1: 1.1 reaches full power at about 96% stick instead of 100%
    // (2026-12-09). 1 = the old curve
    public static double DRIVE_STICK_GAIN = 1.1;
    // Smallest turn power used outside the tolerance, so it doesn't stall just short of the target. At a 12.5 V battery,
    // scaled up as the battery drops. 2026-12-04 teleop: at 0.06 (not scaled) the aim stalled 3-4 deg short for up to
    // 16 s (0.07-0.08 sent at 9.7-10.5 V, about 0.06 at 12.5 V), so auto shoot never fed. About 0.075 at 12.5 V
    // turned it slowly, 0.096 turned it
    public static double ROTATE_MIN_POWER = 0.09;
    public static double ROTATE_TOLERANCE_DEG = 1;
    // Aiming at the HIVE the tolerance is also at most this many inches sideways at the shot distance (atan), so far
    // shots get a tighter one: 0.6 deg at 57 in, 0.5 at 70. 2026-12-11: it sat ~0.7 deg off inside the 1 deg, and past
    // 58 in each degree costs ~1 in of gap, so 13-33% of aimed standing far loops failed the shot check (none at 0 deg
    // off). 1000 = only ROTATE_TOLERANCE_DEG
    public static double ROTATE_TOLERANCE_INCHES = 0.6;

    // ---------------- Tuning: aim turn profile (AIM_PROFILE) ----------------
    // True = the turn follows a speed profile: it asks for the turn rate it can still stop from (sqrt(2 decel err)),
    // or AIM_RATE_PER_DEG x err close in, plus the aim's own rate, and sets the power from the measured
    // power-to-turn-rate (feedforward) plus a little for the rate error. False = the old ROTATE_KP / KD / KF.
    // 2026-12-11 teleop logs: after RT the aim swung past by 10-20 deg (-41 -> +17 -> -18) and took 0.41 s median /
    // 0.92 s p90 to get within 4 deg; while strafing it trailed the aim by a median 10 deg (KF 0.15 is half of what
    // the robot needs)
    public static boolean AIM_PROFILE = true;
    // Turn deceleration it plans to stop with, deg/s^2. 2026-12-12: 600 -> 250, it jittered at full power
    // Lower it if it still swings past after big turns
    public static double AIM_DECEL_DPS2 = 250;
    // Close in: deg/s asked per degree off. 2026-12-12: 10 -> 3, same jitter. Lower if it wobbles at the end
    public static double AIM_RATE_PER_DEG = 3;
    public static double AIM_MAX_RATE_DPS = 360;
    // Power to start turning (static friction) and per rad/s of turn, at 12.5 V (scaled with the battery like
    // ROTATE_MIN_POWER). Fit 2026-12-11: ~190-210 deg/s per unit power above ~0.07
    public static double TURN_KS = 0.07;
    public static double TURN_KV = 0.27;
    // Power per rad/s the robot turns slower than asked. 2026-12-12: 0.15 -> 0.05, the reading lags
    public static double TURN_RATE_KP = 0.05;
    // Fine aim (useFineAim(), Cayden teleop): the tolerance is this many inches sideways at the shot distance (at least
    // FINE_AIM_MIN_DEG), and outside it the turn never asks for less than FINE_AIM_CREEP_DPS with the static friction
    // power always on, so it keeps creeping in instead of stalling. 2026-12-14 Cayden teleop: the plain profile asks
    // under 2 deg/s inside ~0.7 deg, which drops the friction power, so it sat 0.5-2 deg off at 55-80 in (~1 in of gap
    // per degree there, the far volleys fed at -1 to +2 in)
    public static double FINE_AIM_TOLERANCE_INCHES = 0.25;
    public static double FINE_AIM_MIN_DEG = 0.15;
    public static double FINE_AIM_CREEP_DPS = 4;
    // 2026-12-18 Cayden teleop: standing still the aim target jumped ~0.85 deg loop to loop (p90 2.5) and the fine aim
    // chased each jump with the friction power on, so the robot turned back and forth (turn power flipped ~2x/s, aim
    // err median 0.85 deg vs 0.5 in TeleOpWorkingBot). Now, fine aim only: the target it turns to is smoothed over
    // AIM_TARGET_SMOOTH_SECONDS (moved along by the target's own rate, so a moving aim doesn't lag), a jump over
    // AIM_TARGET_JUMP_DEG is taken at once, and once inside the tolerance it holds still until the smoothed error
    // grows past FINE_AIM_RELEASE_DEG. Still wobbles: raise these. Sits off too far: lower FINE_AIM_RELEASE_DEG.
    // The logged aim_err and the feed check use the raw target. 0 smooth seconds / 0 release = off
    public static double AIM_TARGET_SMOOTH_SECONDS = 0.15;
    public static double AIM_TARGET_JUMP_DEG = 6;
    public static double FINE_AIM_RELEASE_DEG = 0.6;
    // Standing still the aim leads for no speed, up to AIM_FULL_SPEED it fades in. 2026-12-19, 12-18 Cayden logs:
    // standing still the target moved 0.1 deg a row while the robot didn't turn, but 0.9 (p90 2.4) once it turned
    // even 1-4 deg/s. The aim's own small turns read as ~1-3 in/s and the lead moves the target ~0.9 deg per in/s at
    // 58 in, so it kept chasing until RT was let go. Still jitters: raise AIM_STILL_SPEED. 0 and 0 = off.
    // The feed check still uses the measured speed
    public static double AIM_STILL_SPEED = 2.5;
    public static double AIM_FULL_SPEED = 6;
    // While aiming, the drive power is cut so the turn always gets its power (instead of everything scaled down
    // together, which halved the turn at full strafe power). False = the old scaling
    public static boolean AIM_TURN_PRIORITY = true;

    // ---------------- Tuning: transfer and intake ----------------
    // Transfer power for g2's right bumper, a (backwards) and auto shoot feeding
    public static double SHOOT_TRANSFER_POWER = 1.0;
    // Intake power whenever the transfer spins (the shooting tests use this)
    public static double SHOOT_INTAKE_POWER = 1.0;
    // g2 right trigger intake power, lower while g1 holds either trigger and the transfer is off
    public static double INTAKE_POWER = 1.0;
    public static double INTAKE_WITH_TRANSFER_POWER = 0.6;
    // g2 left trigger runs the intake backwards: light below OUTTAKE_FULL_TRIGGER, full past it
    public static double OUTTAKE_LIGHT_POWER = -1.0;
    public static double OUTTAKE_FULL_POWER = -1.0;
    public static double OUTTAKE_FULL_TRIGGER = 0.95;
    // Intake power while g2 a runs the transfer backwards
    public static double REVERSE_INTAKE_POWER = -1.0;
    // Triggers past this count as pressed
    public static double INTAKE_TRIGGER_PRESSED = 0.1;
    // g2 y runs the transfer forward this long (the preload), seconds
    // 192 rpm servo: 0.35 x 94/192, plus 10% for spinning up, then -9% and +7% (2026-12-19 driver). The autos'
    // TRANSFER_TAIL_TIME is still 0.19
    public static double TRANSFER_STEP_SECONDS = 0.185;
    private long transferStepEndNanos = 0;
    // When auto shoot feeds: Shooter/AutoShootCheck has the tuning, the autos use the same check
    private final AutoShootCheck shootCheck = new AutoShootCheck();
    // Auto shoot predicts the flywheel RPM this long after the feed starts, seconds (the autos keep
    // ShotCalculator.RELEASE_DELAY 0.15). Only the RPM: the aim must be right when it feeds, a ball can leave
    // sooner than this (teleop logs 12-04 to 12-07: 10% of a volley's first balls left within 0.28 s of the transfer
    // starting, later balls p10 0.40 s, median 0.50). With 0.15 it waited out every shot's RPM dip although the
    // flywheel is back in about 0.24 s, before the next ball gets there. The release RPM is still held within
    // AutoShootCheck.MAX_RELEASE_RPM_RATE x this of the RPM now. Lower it if balls after the first go short
    // Times above are with the old 94 rpm servo. 2026-12-12: 0.3 -> 0.25 for the 192 rpm one. Replayed on auto
    // volley logs: 0.15 stopped on half the loops while the flywheel was recovering, nearly all for nothing
    public static double FEED_LEAD_TIME = 0.25;
    // FEED_LEAD_TIME only within this many seconds of the last counted shot (the rest of a volley). A volley's first
    // ball may already sit high and leave in 0.28 s, so it uses RELEASE_DELAY
    public static double FEED_LEAD_AFTER_SHOT_SECONDS = 3;
    private double lastShotSeconds = Double.NEGATIVE_INFINITY;
    // Auto shoot also waits until the robot is within this many degrees of the aim and turning less than this many
    // deg/s faster or slower than the aim heading moves. 2026-12-10: the shot check takes the turn rate as constant,
    // so it fed while swinging in 13-30 deg off at 100-170 deg/s (12 of 43 volleys), but the turn slows near the aim
    // and creeps the last 3-5 deg, so the first balls left 3-4 deg off (23:47 run, balls 17-18 and 26-27).
    // 180 / 1000 turns it off
    public static double FEED_MAX_AIM_ERROR_DEG = 4;
    public static double FEED_MAX_TURN_RATE_DPS = 45;
    // Once a ball is counted, auto shoot keeps the transfer going this long whatever the shot check says (still aiming,
    // a shot from here, g2 not holding). The next ball can't leave that soon (12-11 logs: balls in a running feed came
    // 0.46 s apart at p5, 0.56 median), and the check then decides for that ball as before. Stopping and restarting in
    // the dip cost ~0.36 s a time. 0 = off
    // Times above are with the old 94 rpm servo. 2026-12-12: 0.25 -> 0.12 for the 192 rpm one
    public static double FEED_BRIDGE_SECONDS = 0.12;
    // useVolleyFeed(): the rest of a volley is balls within this many seconds of the last one (they come 0.3-0.6 s apart)
    public static double VOLLEY_FEED_SECONDS = 1.5;
    public boolean isNoShotBlocked() { return shootCheck.noShotBlocked; }

    // ---------------- Tuning: strafing (LT) ----------------
    // The strafe line runs along x, this many inches from the field center (along y) on the robot's side, measured
    // to the robot's center. Bigger = strafes further from the HIVE. Auto shot 1 is at about 52
    public static double STRAFE_LINE_DISTANCE = 48;
    // How far the robot strafes to the left and to the right of our HIVE, as seen from the shooter looking at it, inches
    public static double STRAFE_LEFT = 32;
    public static double STRAFE_RIGHT = 32;
    // Power along the line while strafing. Faster makes the moving shot math matter more
    // 2026-12-11: 0.8 -> 1.0 (driver). The turn keeps priority while aiming (AIM_TURN_PRIORITY)
    public static double STRAFE_POWER = 1.0;
    // Getting onto the line: power per inch away, the most power used, and how close counts as on the line
    public static double APPROACH_KP = 0.08;
    public static double APPROACH_MAX_POWER = 1.0;
    public static double APPROACH_TOLERANCE = 2;
    // Power per inch off the line while strafing, keeps it on the line
    public static double LINE_KP = 0.05;
    // Turns around this many inches before the end of the line (the robot slides a little while reversing)
    public static double END_TOLERANCE = 1.5;
    // When holding one spot on the line (tests), stops pushing this close to it, inches
    public static double HOLD_TOLERANCE = 0.3;

    // ---------------- Tuning: turning toward the drive direction (g1 right bumper) ----------------
    // Turns with the same controller and turn priority as the RT aim (2026-12-13, was its own PD at 0.3 power max)
    // Stops turning this close to the drive direction
    public static double TRAVEL_TURN_TOLERANCE_DEG = 4;
    // Only turns while the left stick drives at least this hard
    public static double TRAVEL_TURN_MIN_DRIVE = 0.3;
    // Keeps the same end (intake or back) leading until the other one is this much closer, so driving near
    // sideways doesn't flip between them
    public static double TRAVEL_TURN_SWITCH_DEG = 20;

    // ---------------- Tuning: shooter ----------------
    // Runs the clearance model only while RT / LT is held. It was 9 ms of a 36 ms loop (p90 24 ms, teleop
    // 2026-11-30) every loop. Otherwise the RPM comes from ShotCalculator's model RPM table. False = every loop
    public static boolean MODEL_ONLY_WHILE_AIMING = true;
    // While aiming, the model runs every this many loops. 1 = every loop
    // Replay (2026-11-30) with 2: on the loops in between, the ball's smallest gap to the opening's edge shrank 0.08 in
    // (median), 0.41 (p90), 1.09 at worst (fast strafing and turning). Kept at 1: the aim matters more than the time
    public static int MODEL_EVERY_LOOPS = 1;
    // False = only the lines a driver needs (shot, modes, balls), set by the match teleops
    public boolean debugTelemetry = true;
    private int modelLoop = 0;
    // RPM when the automatic RPM can't be worked out and there was no valid shot yet this run
    public static double FIXED_RPM = 192;
    // Not aiming and no g2 preset: the flywheel spins to the standing shot RPM for where the robot will be this many
    // seconds ahead at its speed now, kept within the RPMs drivers really shoot at (teleop shot targets 12-04 to 12-07:
    // 186 to 240), so an RT press finds it close and doesn't restart the spin up (CustomFlywheel, 40+ RPM jumps).
    // Not field tested yet (2026-12-15)
    public static double SMART_RPM_LOOKAHEAD = 0.5;
    public static double SMART_RPM_MIN = 186;
    public static double SMART_RPM_MAX = 240;
    // g2 right stick presets while g1 isn't aiming, held until g1 aims (2026-12-09, from teleop shot targets 12-04
    // to 12-07: close 186-193, mid about 200, a few 216-218, far 238-240)
    // Lowest at right, going up clockwise (right, down, left, up)
    // Right = ThreeCycleAutoBase.FIRST_SHOT_RPM, the preload volley. Also the RPM with no field position
    public static double PRESET_RIGHT_RPM = 191;
    // Down = mid field
    public static double PRESET_DOWN_RPM = 200;
    // Left = between mid field and far
    public static double PRESET_LEFT_RPM = 218;
    // Up = far zone
    public static double PRESET_UP_RPM = 239;

    // ---------------- Tuning: Limelight ----------------
    // Most Limelight position solves per second, more just adds loop time
    public static double LIMELIGHT_SOLVES_PER_SECOND = 15;
    // Telemetry warns after this many seconds with no Limelight tag result
    public static double LIMELIGHT_WARN_SECONDS = 2;
    private long lastLimelightFrameNanos;
    private String limelightInfo = "";
    // Limelight position uses the odometry heading instead of the tags' own (much steadier). false = old tag only solve
    public static boolean USE_ODOMETRY_HEADING = true;
    // While the drive wheels and pods disagree (hit, pushed, pod skipping), the position gets this much less certain
    // per second (square inches), so the Limelight pulls it back quickly. 0 turns it off
    public static double SLIP_VARIANCE_PER_SECOND = 20;
    // Skips Limelight frames while the robot is tilted more than this from how it sat at init (a tilted camera puts
    // the position off). The Control Hub IMU is only read when a Limelight frame is used. false = no IMU reads
    public static boolean USE_TILT_CHECK = true;
    public static double TILT_LIMIT_DEG = 2;
    // While tilted (a pod may be off the ground) the position gets this much less certain per second, square inches
    public static double TILT_VARIANCE_PER_SECOND = 20;
    // Limelight poses averaged together for a g2 back relocalize
    public static int RELOCALIZE_SAMPLES = 5;
    // Also take the heading from the Limelight on relocalize (false keeps the Pinpoint heading)
    public static boolean RELOCALIZE_HEADING = true;

    // ---------------- Tuning: speed estimate ----------------
    // Smoothing time for the speed / acceleration, seconds. Same at any loop time (0 = no smoothing, higher = smoother but slower)
    // The old per loop values 0.5 / 0.2 were about these at 20 ms loops
    public static double VELOCITY_SMOOTHING_TIME = 0.03;
    public static double ACCELERATION_SMOOTHING_TIME = 0.09;

    // ---------------- Tuning: ball count ----------------
    // Count balls leaving from flywheel dips while the transfer feeds (ShotCounter has the thresholds)
    public static boolean COUNT_SHOTS = true;
    // Auto shoot stops after this many balls in one g1 RT / LT press (same as the autos' BALLS_PER_VOLLEY).
    // g2 right bumper still feeds
    public static int BALLS_PER_PRESS = 4;
    // Both triggers have to be let go this long before a press starts a new count, the controllers flicker
    public static double PRESS_RELEASE_SECONDS = 0.3;
    // g2 right bumper does nothing while the robot faces more than this far off the shot, unless g2 back was pressed
    // in the last RB_OVERRIDE_SECONDS
    public static double RB_MAX_AIM_ERROR_DEG = 20;
    public static double RB_OVERRIDE_SECONDS = 30;
    // The counter keeps watching this many seconds after the transfer stops. Auto shoot stops feeding in the same loop
    // the ball's RPM dip starts (the shot isn't ready any more), and the counter used to stop watching right there:
    // 2026-12-04 it counted 0 of ~50 auto shoot balls
    public static double COUNT_AFTER_FEED_SECONDS = 0.4;
    private double lastFeedTime = Double.NEGATIVE_INFINITY;

    private static final double TRIGGER_PRESSED = 0.3;
    private static final double MM_PER_INCH = 25.4;

    private final Robot robot;
    private final Telemetry telemetry;
    private final boolean red;
    private final Limelight limelight;
    // getPosition() uses every HIVE tag, so the Blue class works for both alliances
    private final LimelightBlue limelightPosition;
    private final SlipDetector slipDetector = new SlipDetector();
    private final DcMotorEx[] driveMotors;
    private final double[] wheelVelocities = new double[4];
    // Control Hub IMU, either config type. The first read is level
    private final HubTilt hubTilt;
    private double tiltDeg = 0;
    private boolean tilted = false;
    // Remade only at init, when the start pose changes
    private KalmanPositionFilter positionFilter;
    private long previousUpdateNanos = System.nanoTime();
    private long lastSolveNanos = 0;
    // Loop time for telemetry: this loop, a smoothed average and the slowest in the last second, seconds
    private double loopSeconds = 0, averageLoopSeconds = 0, maxLoopSeconds = 0, shownMaxLoopSeconds = 0;
    private long maxLoopWindowStartNanos = System.nanoTime();
    private boolean firstLoop = true;

    // Last finite Pinpoint reading (mm, mm, radians, mm/s)
    private double pinpointX = 0;
    private double pinpointY = 0;
    private double pinpointHeading = 0;
    private double pinpointVelX = 0;
    private double pinpointVelY = 0;
    private double pinpointTurnRate = 0;
    private boolean havePinpointReading = false;
    private double startPinpointHeading = 0;

    // Driving forward is away from our park wall, unless g1 back set a custom one (stored as a raw Pinpoint heading
    // so Limelight corrections don't turn it)
    private boolean customForward = false;
    private double customForwardPinpointHeading = 0;

    // g2 back relocalize: Limelight minus estimate offsets collected so far
    private boolean relocalizing = false;
    private int relocalizeCount = 0;
    private double relocalizeSumX, relocalizeSumY, relocalizeSumCos, relocalizeSumSin;

    // Smoothed field velocity (in/s) and acceleration (in/s^2)
    private double velX, velY, accelX, accelY;
    // Smoothed turn rate, rad/s counterclockwise
    private double turnRate;

    // A: field heading the intake is turning to
    private boolean flowerTurning = false;
    private double flowerTargetHeading = 0;

    // Right bumper: true = the intake end leads, false = the back leads
    private boolean travelIntakeLeads = true;
    // g1 x toggles: true = the right bumper always turns the intake to lead, false = intake or back, whichever is closer
    private boolean travelIntakeOnly = false;

    private enum StrafeStage { APPROACH, STRAFE }
    private StrafeStage strafeStage = StrafeStage.APPROACH;
    // +1 strafing toward +x, -1 toward -x
    private int strafeDirection = 1;

    // Shooter modes, kept until the other button is pressed
    // True = RT / LT shoot by themselves when ready, false = only g2 right bumper feeds. g2 right stick click switches
    private boolean autoShootMode = true;
    // g2 left stick click last loop, for the ball count 0 press
    private boolean emptyButtonLast = false;
    // This loop's auto shoot feed, for telemetry and the log
    private boolean autoFeeding = false;

    // Balls in the robot, see BallCounter
    private final BallCounter ballCounter;
    // Seconds of flywheel readings saved with each counted shot in the tags file
    public static double SHOT_READINGS_SECONDS = 0.4;
    private final ShotCounter shotCounter;
    private int lastShots = 0;

    // Results of this loop's getPowers(), used by getState()
    private ShotCalculator.Shot shot = null;
    private KalmanPositionFilter.FieldPosition lastPosition = null;
    private boolean limelightSolved = false;
    private Pose lastLimelightPose = null;
    // Limelight since the last log row (takeLimelightRow): results that came (with or without tags), frames with tags
    // that were solved, poses the filter used (or reset to), the most tags in one frame, and why the last solved frame
    // wasn't used. The log could only tell "no pose" before, not whether there was no frame, no tag or a check said no
    private int rowResults, rowFrames, rowUsed, rowMaxTags;
    private String rowWhy = "";
    // Limelight pose minus the filter's estimate at image time, summed over the row's poses the filter weighed (used or
    // rejected), for takeLimelightErrorRow. Heading only from frames whose heading came from the tags
    private double rowErrX, rowErrY, rowErrHeading, rowErrDistance;
    private int rowErrCount, rowErrHeadingCount;
    // getStatus() at init (pipeline, type, fps), empty until it answers
    private String limelightStatus = "";
    private long lastStatusNanos = 0;
    private double lastHeadingError = 0;
    private double g2BackSeconds = Double.NEGATIVE_INFINITY;

    // g2 right bumper shoots only while facing within RB_MAX_AIM_ERROR_DEG of the shot (no shot = allowed), or for
    // RB_OVERRIDE_SECONDS after g2 back
    private boolean rbAllowed() {
        if (Math.abs(lastHeadingError) <= Math.toRadians(RB_MAX_AIM_ERROR_DEG)
                || System.nanoTime() / 1e9 - g2BackSeconds <= RB_OVERRIDE_SECONDS) {
            return true;
        }
        telemetry.addData("g2 RB", "BLOCKED: %.0f deg off the shot, g2 back allows it for %.0f s",
                Math.toDegrees(Math.abs(lastHeadingError)), RB_OVERRIDE_SECONDS);
        return false;
    }

    // Reused every loop so getPowers() / getState() don't make new objects
    private final MotorPowers drivePowers = new MotorPowers();
    private final double[] state = new double[4];
    // Field (x, y) power set by the strafe
    private double fieldPowerX, fieldPowerY;

    // True = this teleop shoots with SweepShotConfig's settings instead of the older ones. Called from the constructor,
    // return a constant
    protected boolean useSweepShotConfig() {
        return SweepShotConfig.USE_BY_DEFAULT;
    }

    // True = the aim keeps creeping in slowly to a tighter tolerance (FINE_AIM_*). Return a constant
    protected boolean useFineAim() {
        return false;
    }

    // True = once a ball of this RT / LT press is out, auto shoot keeps feeding the rest unless the simulated ball
    // misses by more than AutoShootCheck.VOLLEY_NEEDED_GAP (within VOLLEY_FEED_SECONDS of the last ball). Return a
    // constant
    protected boolean useVolleyFeed() {
        return false;
    }

    public WorkingBotButtonMap(OpMode op, Robot r, boolean red) {
        super(op, r);
        robot = r;
        telemetry = op.telemetry;
        this.red = red;
        Limelight ll = null;
        try {
            ll = new Limelight(r);
            ll.useAprilTagPipeline();
        } catch (Exception e) {
            // No Limelight plugged in or configured, teleop still drives on the Pinpoint alone (noted below)
        }
        limelight = ll;
        lastLimelightFrameNanos = System.nanoTime();
        if (ll != null) {
            // Shows the address from the robot config. On 2026-11-30 it was 192.168.43.1 (the hub itself), so no frame
            // ever came; a new config with Scan should give the Limelight's own address (172.29.0.1 over USB)
            limelightInfo = ll.getConnectionInfo();
        }
        if (ll == null) {
            initNotes.add("Limelight not found, running without it");
        }
        ballCounter = new BallCounter(g1);
        shotCounter = new ShotCounter(r.shootMotor);
        limelightPosition = new LimelightBlue(limelight, telemetry);
        // Starts from where the auto ended. Without an auto, or one that ended too long ago (a practice run, then the
        // robot was carried back), from the corner by our park spot (SimpleParkBase start). g1 x / y at init switch
        // From memory, or the file after an app crash / restart
        TeleOpData.loadAutoEndPose();
        double autoAge = TeleOpData.autoEndAgeSeconds();
        // Odometry since the save if the Pinpoint still has the auto's count, see TeleOpData.currentAutoPose
        // Never a pose from the other alliance's auto
        otherAllianceAuto = TeleOpData.autoEndPose != null && TeleOpData.autoRed != red;
        autoPose = autoAge <= autoPoseMaxAge() && !otherAllianceAuto ? TeleOpData.currentAutoPose() : null;
        autoPoseFinished = TeleOpData.autoFinished;
        autoPoseAgeSeconds = autoAge;
        autoPoseAgeUnknown = TeleOpData.autoEndAgeUnknown();
        staleAutoAgeSeconds = TeleOpData.autoEndPose != null && autoPose == null && !otherAllianceAuto
                ? autoAge : Double.NaN;
        cornerPose = red ? SimpleParkBase.RED_START : SimpleParkBase.BLUE_START;
        setStartPose(autoPose != null);
        // Shot settings for this op mode: the older ones, or the RPM sweep fit (SweepShotConfig), picked in code
        SweepShotConfig.apply(useSweepShotConfig());
        // The model's RPM by distance, for when not aiming and as the model's starting guess. Made on the PC
        // (tools/gen_model_table.ps1). If the settings changed since, it's built here on its own thread (a few seconds,
        // the tested table is used until then)
        if (ShotCalculator.USE_CLEARANCE_MODEL) {
            ShotCalculator.loadOrBuildModelTable();
            if (ShotCalculator.isSavedTableStale()) {
                initNotes.add("RPM table out of date, building it now. Run tools/gen_model_table.ps1 and upload");
            }
        }
        DcMotorEx[] motors = r.getDriveMotors();
        boolean allMotors = true;
        for (DcMotorEx m : motors) {
            allMotors &= m != null;
        }
        driveMotors = allMotors ? motors : null;
        hubTilt = USE_TILT_CHECK ? new HubTilt(op.hardwareMap) : null;
        if (hubTilt != null && !hubTilt.isFound()) {
            initNotes.add("Control Hub IMU not in the config, no tilt check");
        }
        // Level is how the robot sits at init (the floor and hub mount are never quite flat)
        updateTilt();
        for (String note : initNotes) {
            telemetry.addLine(note);
        }
        addStartPoseTelemetry();
    }

    // Call from the op mode's start(): the auto pose is used once, a later teleop run starts somewhere else. Not at
    // init, so leaving one teleop's init for another still finds it
    public void onStart() {
        TeleOpData.clearAutoEndPose();
    }

    // Auto poses older than this are not used, seconds. CornerParkTeleOp takes any age
    protected double autoPoseMaxAge() {
        return AUTO_POSE_MAX_AGE_SECONDS;
    }

    // ---------------- Init checks (start pose and Limelight) ----------------
    // An auto pose older than this at teleop init is not used, seconds. Counts from the auto's stop
    public static double AUTO_POSE_MAX_AGE_SECONDS = 90;
    // Limelight pose solves per second during init, to compare with the start pose
    public static double INIT_LIMELIGHT_SOLVES_PER_SECOND = 5;
    // Init warns when the Limelight pose and the start pose are further apart than this, inches / degrees
    public static double START_POSE_WARN_INCHES = 6;
    public static double START_POSE_WARN_DEG = 10;
    // False = no g1 x / y start pose choice at init (the strafe tests always start in the corner)
    public boolean startPoseChoice = true;
    // Problems found while building, shown again on every init screen (init_loop telemetry replaces init's)
    private final java.util.List<String> initNotes = new java.util.ArrayList<>();
    private final Pose autoPose, cornerPose;
    private final double staleAutoAgeSeconds;
    // The auto ran to its end (else it was cut off), and its pose's age at init
    private final boolean autoPoseFinished;
    private final double autoPoseAgeSeconds;
    private final boolean autoPoseAgeUnknown;
    // The saved pose came from the other alliance's auto, not used
    private final boolean otherAllianceAuto;
    private Pose startPose;
    private boolean startFromAuto;
    private boolean initBLast = false;
    private long lastInitSolveNanos = 0, initRateWindowNanos = System.nanoTime();
    private int initFramesInWindow = 0, initTags = 0;
    private double initFramesPerSecond = 0;
    private Pose initLimelightPose = null;
    private long initLimelightPoseNanos = 0;

    // Starts the position filter over from the auto's end pose or the park corner. Only before the first loop
    private void setStartPose(boolean fromAuto) {
        startFromAuto = fromAuto && autoPose != null;
        startPose = startFromAuto ? autoPose : cornerPose;
        positionFilter = new KalmanPositionFilter(startPose);
    }

    private void addStartPoseTelemetry() {
        String from = !startFromAuto ? "corner start pose"
                : String.format(Locale.US, "%s (%s, %s)",
                autoPoseFinished ? "full auto end pose" : "cut off auto end pose",
                autoPoseAgeUnknown ? "age unknown, hub clock reset"
                        : String.format(Locale.US, "%.0f s old", autoPoseAgeSeconds),
                TeleOpData.autoPoseSource);
        if (!startFromAuto && !Double.isNaN(staleAutoAgeSeconds)) {
            from += String.format(Locale.US, " (auto pose %.0f s old, not used)", staleAutoAgeSeconds);
        }
        if (otherAllianceAuto) {
            from += red ? " (auto pose is from a Blue auto, not used)" : " (auto pose is from a Red auto, not used)";
        }
        telemetry.addData("Start pose", "%s (%.1f, %.1f, %.0f deg)", from, startPose.x(), startPose.y(),
                Math.toDegrees(startPose.heading()));
        if (startPoseChoice) {
            telemetry.addLine(autoPose != null ? "b (g1 or g2) = switch between the auto pose and the corner"
                    : "no auto pose, starting in the corner");
        }
    }

    // Call from the op mode's init_loop(): start pose choice, Limelight check and the init notes
    public void initLoop() {
        if (startPoseChoice) {
            boolean b = g1.b || g2.b;
            if (b && !initBLast && autoPose != null) setStartPose(!startFromAuto);
            initBLast = b;
        }
        // An init press shouldn't count as a press at the start
        g1.xWasPressed();
        g1.bWasPressed();
        g2.bWasPressed();
        for (String note : initNotes) {
            telemetry.addLine(note);
        }
        if (ShotCalculator.isModelTableBuilding()) {
            telemetry.addLine("RPM table building...");
        }
        addStartPoseTelemetry();
        checkLimelightAtInit();
    }

    // Shows whether the Limelight answers, how many tag frames a second it sends, and how far its pose is from the
    // start pose. On 2026-11-30 a wrong config address gave no frames for days without anyone seeing it
    private void checkLimelightAtInit() {
        if (limelight == null) {
            telemetry.addLine("LIMELIGHT: NOT FOUND (robot config has no \"limelight\")");
            return;
        }
        long now = System.nanoTime();
        limelight.update();
        if (limelight.isNewFrame()) {
            initFramesInWindow++;
            lastLimelightFrameNanos = now;
            initTags = limelight.getFiducialResults().size();
            if (initTags > 0 && now - lastInitSolveNanos >= 1e9 / INIT_LIMELIGHT_SOLVES_PER_SECOND) {
                lastInitSolveNanos = now;
                // The tags' own heading, the odometry hasn't moved yet so it can't check anything
                limelightPosition.knownHeading = Double.NaN;
                Pose p = limelightPosition.getPedroPose();
                if (p != null) {
                    initLimelightPose = p;
                    initLimelightPoseNanos = now;
                }
            }
        }
        if (now - initRateWindowNanos >= 1_000_000_000L) {
            initFramesPerSecond = initFramesInWindow * 1e9 / (now - initRateWindowNanos);
            initFramesInWindow = 0;
            initRateWindowNanos = now;
        }
        // Its own status once a second until it answers: a pipeline that isn't AprilTag ("fiducial") sees no tags
        if (limelightStatus.isEmpty() && limelight.isConnected() && now - lastStatusNanos >= 1_000_000_000L) {
            lastStatusNanos = now;
            String status = limelight.readStatus();
            if (status != null) {
                limelightStatus = status;
            }
        }
        if (!limelightStatus.isEmpty()) {
            boolean aprilTag = limelightStatus.contains("fiducial");
            telemetry.addData(aprilTag ? "Limelight status" : "LIMELIGHT PIPELINE IS NOT APRILTAG", limelightStatus);
        }
        double sinceFrame = (now - lastLimelightFrameNanos) / 1e9;
        if (!limelight.isConnected()) {
            telemetry.addData("LIMELIGHT", "NOT ANSWERING, check the config address / USB port (%s)", limelightInfo);
        } else if (sinceFrame > 1) {
            telemetry.addData("Limelight", "answers, no tags in view for %.0f s (fine if no HIVE tag is in sight)",
                    sinceFrame);
        } else {
            telemetry.addData("Limelight", "OK, %.0f tag frames/s, %d tags", initFramesPerSecond, initTags);
        }
        if (initLimelightPose != null && now - initLimelightPoseNanos < 1_000_000_000L) {
            double dist = Math.hypot(initLimelightPose.x() - startPose.x(), initLimelightPose.y() - startPose.y());
            double turn = Math.toDegrees(Math.abs(Math.IEEEremainder(
                    initLimelightPose.heading() - startPose.heading(), 2 * Math.PI)));
            boolean off = dist > START_POSE_WARN_INCHES || turn > START_POSE_WARN_DEG;
            telemetry.addData(off ? "START POSE LOOKS WRONG" : "Limelight pose",
                    "(%.1f, %.1f, %.0f deg), %.1f in / %.0f deg from the start pose%s", initLimelightPose.x(),
                    initLimelightPose.y(), Math.toDegrees(initLimelightPose.heading()), dist, turn,
                    off ? ". The Limelight corrects it after start, or g2 back relocalizes" : "");
        }
    }

    @Override
    public MotorPowers getPowers() {
        readG2Buttons();
        long startNanos = System.nanoTime();
        robot.pinpointUpdate();
        readPinpoint();
        long pinpointNanos = System.nanoTime();
        KalmanPositionFilter.FieldPosition position = updatePosition();
        long positionNanos = System.nanoTime();
        maxPinpointMs = Math.max(maxPinpointMs, (pinpointNanos - startNanos) / 1e6);
        maxPositionMs = Math.max(maxPositionMs, (positionNanos - pinpointNanos) / 1e6);
        boolean fieldPoseKnown = positionFilter.hasFieldPose();

        if (g1.backWasPressed()) {
            customForward = true;
            customForwardPinpointHeading = pinpointHeading;
        }
        boolean g2Back = g2.backWasPressed();
        if (g2Back) {
            g2BackSeconds = System.nanoTime() / 1e9;
        }
        if (g2Back && limelight != null) {
            relocalizing = true;
            relocalizeCount = 0;
            relocalizeSumX = relocalizeSumY = relocalizeSumCos = relocalizeSumSin = 0;
        }

        // Left stick only, the dpad doesn't drive
        getMovement(g1.left_stick_x, g1.left_stick_y, stickMovement);
        // Stick gain: full power comes a bit before the stick's edge. The length is capped at 1, so the direction
        // (diagonals included) doesn't change
        double stickLength = Math.hypot(stickMovement[0], stickMovement[1]);
        double stickScale = stickLength > 0 ? Math.min(DRIVE_STICK_GAIN, 1 / stickLength) : 0;
        double forward = stickMovement[0] * stickScale;
        double right = stickMovement[1] * stickScale;
        // The right stick turns, the bumpers only start the automatic turns below
        double driverRotate = getRotation(g1.right_stick_x);
        boolean driverTranslating = forward != 0 || right != 0;
        boolean driverRotating = driverRotate != 0;

        boolean strafeHeld = isStrafeHeld();
        boolean aimHeld = isAimHeld();
        boolean aiming = (strafeHeld || aimHeld) && fieldPoseKnown;
        lastAiming = aiming;
        if (!strafeHeld || driverTranslating) {
            // Getting back onto the line first once the trigger is held again or the driver lets go
            strafeStage = StrafeStage.APPROACH;
        }
        // B turns the strafe around. Read every loop so an old press doesn't count later
        if (g1.xWasPressed() && travelToggleEnabled()) {
            travelIntakeOnly = !travelIntakeOnly;
        }
        if (g1.bWasPressed() && strafeStage == StrafeStage.STRAFE) {
            strafeDirection = -strafeDirection;
        }

        long aimStartNanos = System.nanoTime();
        // The clearance model only while aiming: otherwise the heading isn't used, and the model RPM table (built at
        // init) gives the RPM, also for shooting without aiming
        boolean wantModel = ShotCalculator.USE_CLEARANCE_MODEL && (aiming || !MODEL_ONLY_WHILE_AIMING);
        // Every MODEL_EVERY_LOOPS loops, the loops in between reuse its last correction on this loop's plain aim
        boolean useModel = wantModel && (modelLoop++ % Math.max(1, MODEL_EVERY_LOOPS) == 0);
        double aimSpeedScale = aimSpeedScale();
        shot = fieldPoseKnown ? ShotCalculator.solve(position.xInches, position.yInches, position.headingRadians,
                velX * aimSpeedScale, velY * aimSpeedScale, accelX * aimSpeedScale, accelY * aimSpeedScale,
                aimTargetRate(), red, useModel, wantModel && !useModel, true) : null;
        if (!wantModel) {
            // Run it on the first loop of the next aim
            modelLoop = 0;
        }
        maxAimMs = Math.max(maxAimMs, (System.nanoTime() - aimStartNanos) / 1e6);
        boolean shotValid = shot != null && shot.valid;
        double headingError = shotValid
                ? Math.IEEEremainder(shot.heading - position.headingRadians, 2 * Math.PI) : 0;
        lastPosition = position;
        lastHeadingError = headingError;

        // Pressing g1 left bumper turns to the nearest flower. Read every loop so an old press doesn't count later
        if (flowerTurnEnabled() && g1.leftBumperWasPressed() && fieldPoseKnown) {
            flowerTurning = true;
            flowerTargetHeading = getNearestFlowerHeading(position.xInches - 72, position.yInches - 72);
        }
        // Aiming at the goal wins over the flower turn
        if (driverRotating || aiming) {
            flowerTurning = false;
        }
        // Cayden teleop's dpad drives, they end themselves on any driver input
        boolean autoDriving = updateAutoDrive(position, fieldPoseKnown, autoDriveOut);
        if (autoDriving) {
            flowerTurning = false;
        }

        // Rotation: the driver always wins, then aim while a trigger is held, then the flower turn, otherwise turn
        // toward the drive direction while right bumper is held
        double driveHeading = getDriveHeading(position, fieldPoseKnown);
        double rotate = driverRotate;
        boolean travelTurning = false;
        if (autoDriving && !Double.isNaN(autoDriveOut[2])) {
            rotate = autoDriveOut[2];
        } else if (flowerTurning) {
            double flowerError = Math.IEEEremainder(flowerTargetHeading - position.headingRadians, 2 * Math.PI);
            rotate = getAimRotationPower(flowerError, 0, Math.toRadians(ROTATE_TOLERANCE_DEG));
            if (Math.abs(flowerError) < Math.toRadians(ROTATE_TOLERANCE_DEG)) {
                flowerTurning = false;
            }
        } else if (!driverRotating && aiming && shotValid) {
            if (useFineAim() && AIM_PROFILE) {
                double tolerance = Math.max(Math.toRadians(FINE_AIM_MIN_DEG), Math.min(Math.toRadians(ROTATE_TOLERANCE_DEG),
                        Math.atan2(FINE_AIM_TOLERANCE_INCHES, Math.max(1, shot.distance))));
                double release = Math.max(tolerance, Math.toRadians(FINE_AIM_RELEASE_DEG));
                double error = smoothedAimError(shot.heading, shot.headingRate, position.headingRadians);
                if (Math.abs(error) <= tolerance) {
                    fineAimHolding = true;
                } else if (Math.abs(error) > release) {
                    fineAimHolding = false;
                }
                // Holding: only follows the target's own rate inside the release band, no creep
                rotate = fineAimHolding ? getProfiledRotationPower(error, shot.headingRate, release, 0)
                        : getProfiledRotationPower(error, shot.headingRate, tolerance, FINE_AIM_CREEP_DPS);
            } else {
                double tolerance = Math.min(Math.toRadians(ROTATE_TOLERANCE_DEG),
                        Math.atan2(ROTATE_TOLERANCE_INCHES, Math.max(1, shot.distance)));
                rotate = getAimRotationPower(headingError, shot.headingRate, tolerance);
            }
        } else if (!driverRotating && !aiming && g1.right_bumper) {
            rotate = getTravelTurnPower(forward, right, driveHeading);
            travelTurning = true;
        }
        lastDriveMode = autoDriving ? "auto" : flowerTurning ? "flower" : aiming ? "aim" : travelTurning ? "rb" : "";

        if (debugTelemetry) {
            telemetry.addData("Field pose", "known(%b) x(%.1f) y(%.1f) heading(%.1f deg)", fieldPoseKnown,
                    position.xInches, position.yInches, Math.toDegrees(position.headingRadians));
        }
        if (shotValid) {
            telemetry.addData("Shot", "dist %.1f in, rpm %.0f, aim err %.1f deg",
                    shot.distance, shot.rpm, Math.toDegrees(headingError));
            if (debugTelemetry) {
                telemetry.addData("Moving shot", "opening %.1f in, air %.2f s, aim turns %.0f deg/s, robot %.0f deg/s",
                        shot.openingDistance, shot.flightTime, Math.toDegrees(shot.headingRate), Math.toDegrees(turnRate));
            }
            if (debugTelemetry && ShotCalculator.USE_CLEARANCE_MODEL) {
                String table = ShotCalculator.isModelTableBuilding() ? "building (out of date, run the table script)"
                        : ShotCalculator.isTableFromFile() ? "from PC"
                        : ShotCalculator.isModelTableBuilt() ? "built here (out of date, run the table script)" : "none";
                String mode = shot.fromModel ? "aiming" : shot.modelHeld ? "no shot, holding last"
                        : useModel ? "no shot, table" : "not aiming, table";
                telemetry.addData("Clearance model", "%s, gap %.1f in, RPM table %s", mode, shot.clearance, table);
            }
        } else {
            telemetry.addData("Shot", "none");
        }
        // Shown in matches too: without frames the position is odometry only and drifts
        double sinceFrame = (System.nanoTime() - lastLimelightFrameNanos) / 1e9;
        if (limelight != null && sinceFrame > LIMELIGHT_WARN_SECONDS) {
            telemetry.addData("LIMELIGHT", "no tag results for %.0f s, %s (%s)", sinceFrame,
                    limelight.isConnected() ? "it answers, no tags seen" : "NOT ANSWERING, check the config address",
                    limelightInfo);
        }
        // Tests don't use auto shoot, so they don't show a shoot mode
        String shootMode = !isAutoShootAllowed() ? ""
                : !autoShootMode ? ", shoot normal" : g2.left_bumper ? ", shoot auto (HELD by g2)" : ", shoot auto";
        telemetry.addData("Modes", "rpm %s%s, RB %s%s", getRPMModeName(), shootMode,
                travelIntakeOnly ? "intake leads" : "intake or back",
                relocalizing ? ", RELOCALIZING" : "");
        if (debugTelemetry) {
            telemetry.addData("Position", "sd %.2f in, wheels vs pods %.1f in/s%s", positionFilter.getPositionSigma(),
                    slipDetector.getDifference(), slipDetector.isSlipping() ? ", SLIPPING" : "");
            if (hubTilt != null && hubTilt.isFound()) {
                telemetry.addData("Tilt", "%.1f deg%s", tiltDeg, tilted ? ", TILTED (Limelight skipped)" : "");
            }
            telemetry.addData("Loop", "%.1f ms, avg %.1f ms, max %.1f ms",
                    loopSeconds * 1000, averageLoopSeconds * 1000, shownMaxLoopSeconds * 1000);
        }

        // Translation: an auto drive, otherwise the driver, otherwise strafe while LT is held
        boolean useFieldPower = false;
        if (autoDriving) {
            fieldPowerX = autoDriveOut[0];
            fieldPowerY = autoDriveOut[1];
            useFieldPower = true;
        } else if (strafeHeld && fieldPoseKnown && !driverTranslating) {
            setStrafeFieldPower(position);
            useFieldPower = true;
        }
        double robotForward, robotRight;
        if (useFieldPower) {
            double cos = Math.cos(position.headingRadians);
            double sin = Math.sin(position.headingRadians);
            robotForward = fieldPowerX * cos + fieldPowerY * sin;
            robotRight = fieldPowerX * sin - fieldPowerY * cos;
        } else {
            // Same rotation as Mechanumdrive.fieldOrientedDrive at angle PI / 2 + driveHeading
            double angle = Math.PI / 2 + driveHeading;
            double sin = Math.sin(angle), cos = Math.cos(angle);
            robotForward = sin * forward + cos * right;
            robotRight = sin * right - cos * forward;
            if (fieldPoseKnown) {
                // Field frame for the Cayden teleop's wall braking (also pushes off a wall while turning), then back
                double hcos = Math.cos(position.headingRadians);
                double hsin = Math.sin(position.headingRadians);
                manualField[0] = robotForward * hcos + robotRight * hsin;
                manualField[1] = robotForward * hsin - robotRight * hcos;
                // Cayden teleop: turns by itself in a corner, only while nothing else turns
                boolean assistAllowed = !driverRotating && !aiming && !travelTurning && !flowerTurning;
                double assist = manualTurnAssist(position, manualField, assistAllowed);
                if (assistAllowed && !Double.isNaN(assist)) {
                    rotate = assist;
                    lastDriveMode = "corner";
                }
                if (limitManualDrive(position, manualField, rotate)) {
                    robotForward = manualField[0] * hcos + manualField[1] * hsin;
                    robotRight = manualField[0] * hsin - manualField[1] * hcos;
                }
            }
        }
        if (AIM_TURN_PRIORITY && (aiming || flowerTurning || travelTurning || autoDriving) && rotate != 0) {
            // A wheel gets about |forward| + |right| + |turn|: the drive gives up what the turn needs
            double drive = Math.abs(robotForward) + Math.abs(robotRight);
            double room = Math.max(0, 1 - Math.abs(rotate));
            if (drive > room) {
                double scale = room / drive;
                robotForward *= scale;
                robotRight *= scale;
            }
        }
        return Mechanumdrive.setMotorPowers(robotForward, robotRight, rotate, drivePowers);
    }

    // Clockwise turn power that brings the intake or the back (whichever is closer) around to the way the left stick
    // drives. Uses the stick, not the measured velocity, so it doesn't lag and knows the way at low speed. The drive
    // is field oriented, so the robot keeps going the same way while it turns.
    // Driving straight ahead or back is faster than sideways or diagonal, so the turn pays back
    private double getTravelTurnPower(double forward, double right, double driveHeading) {
        // The stick's drive direction in the robot's frame, same rotation as fieldOrientedDrive
        double cos = Math.cos(driveHeading);
        double sin = Math.sin(driveHeading);
        double robotForward = forward * cos - right * sin;
        double robotRight = right * cos + forward * sin;
        if (Math.hypot(forward, right) < TRAVEL_TURN_MIN_DRIVE) {
            return 0;
        }
        // Counterclockwise angle from the intake end to the drive direction, and from the back
        double intakeError = Math.atan2(-robotRight, robotForward);
        double backError = Math.IEEEremainder(intakeError + Math.PI, 2 * Math.PI);
        double switchMargin = Math.toRadians(TRAVEL_TURN_SWITCH_DEG);
        if (travelIntakeOnly) {
            travelIntakeLeads = true;
        } else if (travelIntakeLeads && Math.abs(backError) + switchMargin < Math.abs(intakeError)) {
            travelIntakeLeads = false;
        } else if (!travelIntakeLeads && Math.abs(intakeError) + switchMargin < Math.abs(backError)) {
            travelIntakeLeads = true;
        }
        return travelTurnPower(travelIntakeLeads ? intakeError : backError);
    }

    // Clockwise turn power for the right bumper turn, error = counterclockwise radians to the drive direction
    protected double travelTurnPower(double error) {
        if (Math.abs(error) < Math.toRadians(TRAVEL_TURN_TOLERANCE_DEG)) {
            return 0;
        }
        // Same turn as the RT aim, the drive gives up power for it (AIM_TURN_PRIORITY)
        return getAimRotationPower(error, 0, Math.toRadians(TRAVEL_TURN_TOLERANCE_DEG));
    }

    // Robot heading measured from the driving forward direction, radians
    private double getDriveHeading(KalmanPositionFilter.FieldPosition position, boolean fieldPoseKnown) {
        if (customForward) {
            return pinpointHeading - customForwardPinpointHeading;
        }
        if (fieldPoseKnown) {
            // Blue parks on the x = 144 wall so forward is -x, red parks on the x = 0 wall so forward is +x
            double forwardHeading = red ? 0 : Math.PI;
            return position.headingRadians - forwardHeading;
        }
        // No field position yet: forward is the way the robot faced when teleop started
        return pinpointHeading - startPinpointHeading;
    }

    // The lines y = x and y = -x split the field into 4 quadrants with one flower each, at the wall on the +x, +y, -x
    // or -y side. Returns the Pedro heading (intake end) that faces that wall
    public static double getNearestFlowerHeading(double x, double y) {
        if (Math.abs(x) > Math.abs(y)) {
            return x > 0 ? 0 : Math.PI;
        }
        return y > 0 ? Math.PI / 2 : -Math.PI / 2;
    }

    // Turn rate the aim target is worked out with: the target's own rate from the last loop, not the measured one.
    // The measured one moved the target ~6 deg per rad/s of the robot's own turning, which made it jitter (2026-12-12)
    // Auto shoot's simulated ball still uses the measured rate
    private double aimTargetRate() {
        return shot != null && shot.valid ? shot.headingRate : 0;
    }

    // Share of the measured speed the aim leads for: 0 up to AIM_STILL_SPEED, all of it from AIM_FULL_SPEED
    private double aimSpeedScale() {
        double speed = Math.hypot(velX, velY);
        if (speed <= AIM_STILL_SPEED) {
            return 0;
        }
        if (speed >= AIM_FULL_SPEED || AIM_FULL_SPEED <= AIM_STILL_SPEED) {
            return 1;
        }
        // The speed used goes 0 -> AIM_FULL_SPEED in a straight line, no step at either end
        return (speed - AIM_STILL_SPEED) / (AIM_FULL_SPEED - AIM_STILL_SPEED) * AIM_FULL_SPEED / speed;
    }

    // Fine aim's smoothed target heading (AIM_TARGET_SMOOTH_SECONDS), NaN = start over. Starts over (and stops
    // holding) when the fine aim didn't run for over 0.2 s, so a new aim starts on the raw target
    private double smoothedAimTarget = Double.NaN;
    private long smoothedAimNanos = 0;
    private boolean fineAimHolding = false;

    // Heading error to the smoothed target, radians counterclockwise. targetRate moves the smoothed target along, so it
    // only smooths the jitter, not the aim's own turning
    private double smoothedAimError(double target, double targetRate, double heading) {
        long now = System.nanoTime();
        double dt = (now - smoothedAimNanos) / 1e9;
        smoothedAimNanos = now;
        if (Double.isNaN(smoothedAimTarget) || dt > 0.2 || AIM_TARGET_SMOOTH_SECONDS <= 0) {
            smoothedAimTarget = target;
            if (dt > 0.2) {
                fineAimHolding = false;
            }
        } else {
            double predicted = smoothedAimTarget + targetRate * dt;
            double diff = Math.IEEEremainder(target - predicted, 2 * Math.PI);
            smoothedAimTarget = Math.abs(diff) > Math.toRadians(AIM_TARGET_JUMP_DEG) ? target
                    : predicted + diff * (1 - Math.exp(-dt / AIM_TARGET_SMOOTH_SECONDS));
        }
        return Math.IEEEremainder(smoothedAimTarget - heading, 2 * Math.PI);
    }

    // targetRate = how fast the target heading moves, rad/s counterclockwise (0 for a target that stays put)
    // tolerance = radians off where it stops correcting (only follows the target's rate)
    protected double getAimRotationPower(double error, double targetRate, double tolerance) {
        if (AIM_PROFILE) {
            return getProfiledRotationPower(error, targetRate, tolerance, 0);
        }
        // Keeps turning with the target, even inside the tolerance
        double feedforward = targetRate * ROTATE_KF;
        if (Math.abs(error) < tolerance) {
            return -Math.max(-ROTATE_MAX_POWER, Math.min(ROTATE_MAX_POWER, feedforward));
        }
        // Counterclockwise power: toward the target, minus some for how fast it closes in
        double ccw = error * ROTATE_KP + (targetRate - turnRate) * ROTATE_KD;
        if (Math.signum(ccw) == Math.signum(error)) {
            // Still pushing toward the target, keep at least the min power so it doesn't stall
            double minPower = ROTATE_MIN_POWER * Math.min(1.6, robot.getShooterVoltageScale());
            ccw = Math.signum(error) * Math.max(minPower, Math.abs(ccw));
        }
        // Pushing the other way means it comes in too fast, that brakes it
        ccw = Math.max(-ROTATE_MAX_POWER, Math.min(ROTATE_MAX_POWER, ccw + feedforward));
        // Headings grow counterclockwise and rotation power is clockwise
        return -ccw;
    }

    // AIM_PROFILE: asks for the turn rate it can still stop from at AIM_DECEL_DPS2 (AIM_RATE_PER_DEG x err close in) on
    // top of the target's own rate, then power = TURN_KS + TURN_KV x rate + TURN_RATE_KP x (rate - measured rate).
    // creepDps > 0 (fine aim): outside the tolerance it asks for at least that and always adds the static friction power
    private double getProfiledRotationPower(double error, double targetRate, double tolerance, double creepDps) {
        double errDeg = Math.toDegrees(Math.abs(error));
        double profileDps = 0;
        boolean outside = Math.abs(error) >= tolerance;
        if (outside) {
            profileDps = Math.min(AIM_MAX_RATE_DPS,
                    Math.min(Math.sqrt(2 * AIM_DECEL_DPS2 * errDeg), AIM_RATE_PER_DEG * errDeg));
            profileDps = Math.max(profileDps, creepDps);
        }
        double rateCmd = targetRate + Math.signum(error) * Math.toRadians(profileDps);
        double volts = Math.min(1.6, robot.getShooterVoltageScale());
        double ccw = TURN_KV * volts * rateCmd + TURN_RATE_KP * (rateCmd - turnRate);
        // Static friction: only while it should be turning at all (2 deg/s = 0.5 deg off)
        if (Math.abs(rateCmd) > Math.toRadians(2) || (creepDps > 0 && outside)) {
            ccw += Math.signum(rateCmd) * TURN_KS * volts;
        }
        ccw = Math.max(-ROTATE_MAX_POWER, Math.min(ROTATE_MAX_POWER, ccw));
        // Headings grow counterclockwise and rotation power is clockwise
        return -ccw;
    }

    // ---------------- Tuning: radial strafe (tests only) ----------------
    // Instead of along the strafe line, back and forth straight toward and away from our CELL, at the HIVE's x.
    // Robot center distance from the CELL at the near and far ends, inches (farther hits the wall), and the power
    public static double RADIAL_NEAR = 26;
    public static double RADIAL_FAR = 48;
    public static double RADIAL_POWER = 0.6;
    // Where it sits for the hold at the end, inches from the CELL
    public static double RADIAL_HOLD = 37;

    // Inches to the nearer end of the strafe (or radial) line, for tests that only feed near or away from the ends.
    // NaN until strafing
    private double lastEndDistance = Double.NaN;
    public double getEndDistance() { return lastEndDistance; }
    public double getAccelX() { return accelX; }
    public double getAccelY() { return accelY; }

    // True = LT drives toward and away from the CELL (RADIAL_ settings) instead of along the strafe line. Tests only
    protected boolean isRadialStrafe() { return false; }

    // Back and forth straight toward and away from our CELL. Same stages as the strafe
    private void setRadialFieldPower(KalmanPositionFilter.FieldPosition position) {
        double hiveX = 72 + (red ? -ShotCalculator.HIVE_X_FROM_CENTER : ShotCalculator.HIVE_X_FROM_CENTER);
        double side = position.yInches >= 72 ? 1 : -1;
        double cellY = 72 + side * ShotCalculator.CELL_Y_FROM_CENTER;
        double nearY = cellY + side * RADIAL_NEAR;
        double farY = cellY + side * RADIAL_FAR;
        double minY = Math.min(nearY, farY);
        double maxY = Math.max(nearY, farY);
        double holdX = getStrafeHoldX();
        double targetY = !Double.isNaN(holdX) ? cellY + side * RADIAL_HOLD
                : Math.max(minY, Math.min(maxY, position.yInches));
        if (strafeStage == StrafeStage.APPROACH || !Double.isNaN(holdX)) {
            double errorX = hiveX - position.xInches;
            double errorY = targetY - position.yInches;
            double distance = Math.hypot(errorX, errorY);
            double tolerance = Double.isNaN(holdX) ? APPROACH_TOLERANCE : HOLD_TOLERANCE;
            if (distance > tolerance || !Double.isNaN(holdX)) {
                double power = distance < tolerance ? 0 : Math.min(APPROACH_MAX_POWER, distance * APPROACH_KP);
                fieldPowerX = distance > 0 ? errorX / distance * power : 0;
                fieldPowerY = distance > 0 ? errorY / distance * power : 0;
                return;
            }
            strafeStage = StrafeStage.STRAFE;
            strafeDirection = (maxY - position.yInches) > (position.yInches - minY) ? 1 : -1;
        }
        if (strafeDirection > 0 && position.yInches >= maxY - END_TOLERANCE) {
            strafeDirection = -1;
        } else if (strafeDirection < 0 && position.yInches <= minY + END_TOLERANCE) {
            strafeDirection = 1;
        }
        lastEndDistance = Math.min(position.yInches - minY, maxY - position.yInches);
        fieldPowerY = strafeDirection * RADIAL_POWER;
        fieldPowerX = Math.max(-0.5, Math.min(0.5, (hiveX - position.xInches) * LINE_KP));
    }

    // Sets the field (x, y) power: get onto the strafe line as fast as possible, then go back and forth along it
    private void setStrafeFieldPower(KalmanPositionFilter.FieldPosition position) {
        if (isRadialStrafe()) {
            setRadialFieldPower(position);
            return;
        }
        double hiveX = 72 + (red ? -ShotCalculator.HIVE_X_FROM_CENTER : ShotCalculator.HIVE_X_FROM_CENTER);
        double side = position.yInches >= 72 ? 1 : -1;
        double lineY = 72 + side * STRAFE_LINE_DISTANCE;
        // Looking at the HIVE from the +y side the shooter's right is -x, from the -y side it is +x
        double rightX = hiveX - side * STRAFE_RIGHT;
        double leftX = hiveX + side * STRAFE_LEFT;
        double minX = Math.min(leftX, rightX);
        double maxX = Math.max(leftX, rightX);

        if (strafeStage == StrafeStage.APPROACH) {
            double targetX = Math.max(minX, Math.min(maxX, position.xInches));
            double errorX = targetX - position.xInches;
            double errorY = lineY - position.yInches;
            double distance = Math.hypot(errorX, errorY);
            if (distance > APPROACH_TOLERANCE) {
                double power = Math.min(APPROACH_MAX_POWER, distance * APPROACH_KP);
                fieldPowerX = errorX / distance * power;
                fieldPowerY = errorY / distance * power;
                return;
            }
            strafeStage = StrafeStage.STRAFE;
            // Head for the far end first so the first sweep is a full one
            strafeDirection = (maxX - position.xInches) > (position.xInches - minX) ? 1 : -1;
        }
        double holdX = getStrafeHoldX();
        if (!Double.isNaN(holdX)) {
            // Sit at holdX on the line instead of going back and forth
            double errorX = holdX - position.xInches;
            double errorY = lineY - position.yInches;
            double distance = Math.hypot(errorX, errorY);
            double power = distance < HOLD_TOLERANCE ? 0 : Math.min(APPROACH_MAX_POWER, distance * APPROACH_KP);
            fieldPowerX = distance > 0 ? errorX / distance * power : 0;
            fieldPowerY = distance > 0 ? errorY / distance * power : 0;
            return;
        }
        if (strafeDirection > 0 && position.xInches >= maxX - END_TOLERANCE) {
            strafeDirection = -1;
        } else if (strafeDirection < 0 && position.xInches <= minX + END_TOLERANCE) {
            strafeDirection = 1;
        }
        lastEndDistance = Math.min(position.xInches - minX, maxX - position.xInches);
        fieldPowerX = strafeDirection * STRAFE_POWER;
        fieldPowerY = Math.max(-0.5, Math.min(0.5, (lineY - position.yInches) * LINE_KP));
    }

    // Keeps the last good reading, a NaN from the Pinpoint would throw in the filter and stop the op mode
    private void readPinpoint() {
        double x = robot.getPinpointX();
        double y = robot.getPinpointY();
        double heading = robot.pinpointAngle();
        if (Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading)) {
            pinpointX = x;
            pinpointY = y;
            pinpointHeading = heading;
            if (!havePinpointReading) {
                havePinpointReading = true;
                startPinpointHeading = heading;
            }
        }
        double vx = robot.getPinpointVelX();
        double vy = robot.getPinpointVelY();
        if (Double.isFinite(vx) && Double.isFinite(vy)) {
            pinpointVelX = vx;
            pinpointVelY = vy;
        }
        double w = robot.getPinpointHeadingVelocity();
        if (Double.isFinite(w)) {
            pinpointTurnRate = w;
        }
    }

    // Compares the drive wheel speeds with the pods, and loosens the estimate while they disagree
    private void updateSlip(double deltaTimeSeconds) {
        if (driveMotors == null || deltaTimeSeconds <= 0) {
            return;
        }
        for (int i = 0; i < 4; i++) {
            wheelVelocities[i] = driveMotors[i].getVelocity();
        }
        // Pinpoint speeds are in its own field frame, turned into the robot frame here
        double cos = Math.cos(pinpointHeading);
        double sin = Math.sin(pinpointHeading);
        double podForward = (cos * pinpointVelX + sin * pinpointVelY) / MM_PER_INCH;
        double podLeft = (-sin * pinpointVelX + cos * pinpointVelY) / MM_PER_INCH;
        if (slipDetector.update(wheelVelocities, podForward, podLeft, deltaTimeSeconds)) {
            positionFilter.addUncertainty(SLIP_VARIANCE_PER_SECOND * deltaTimeSeconds, 0);
        }
    }

    // Reads the Control Hub IMU (slow, so only when a Limelight frame is used) and checks the tilt from level
    private void updateTilt() {
        if (hubTilt == null || !USE_TILT_CHECK) {
            tilted = false;
            return;
        }
        double tilt = hubTilt.readTiltDeg();
        if (!Double.isFinite(tilt)) {
            return;
        }
        tiltDeg = tilt;
        tilted = tiltDeg > TILT_LIMIT_DEG;
    }

    // Runs the filter on this loop's Pinpoint reading plus a Limelight pose when there is a new one
    private KalmanPositionFilter.FieldPosition updatePosition() {
        long now = System.nanoTime();
        double deltaTimeSeconds = (now - previousUpdateNanos) / 1_000_000_000.0;
        previousUpdateNanos = now;
        updateLoopTime(deltaTimeSeconds, now);

        Pose limelightPose = null;
        double latency = 0;
        limelightSolved = false;
        double positionVariance = 0;
        double headingVariance = 0;
        if (limelight != null) {
            limelight.update();
            // Only solve new frames, and not more often than LIMELIGHT_SOLVES_PER_SECOND
            boolean solveDue = now - lastSolveNanos >= 1_000_000_000.0 / LIMELIGHT_SOLVES_PER_SECOND;
            if (solveDue && limelight.isNewFrame()) {
                lastLimelightFrameNanos = now;
                lastSolveNanos = now;
                latency = limelight.getLatencySeconds();
                // The position uses the odometry heading from when the image was taken. Not while relocalizing, which
                // may be fixing a wrong heading
                limelightPosition.knownHeading = USE_ODOMETRY_HEADING && positionFilter.hasFieldPose() && !relocalizing
                        ? positionFilter.headingSecondsAgo(latency) - calculatePosition.PEDRO_HEADING_OFFSET
                        : Double.NaN;
                limelightPose = limelightPosition.getPedroPose();
                limelightSolved = true;
                lastLimelightPose = limelightPose;
                rowFrames++;
                rowMaxTags = Math.max(rowMaxTags, limelightPosition.lastTagCount);
                if (limelightPose == null) {
                    rowWhy = positionFailReason();
                }
                // Frames from far away, from one tag, or taken while moving or turning count for less
                positionVariance = KalmanPositionFilter.limelightPositionVariance(limelightPosition.lastTagDistanceInches,
                        limelightPosition.lastSingleTag, Math.hypot(velX, velY))
                        // Tags of a tipping HIVE: placed at its measured angle, but less sure
                        + limelightPosition.lastExtraVariance;
                headingVariance = KalmanPositionFilter.limelightHeadingVariance(limelightPosition.lastTagDistanceInches,
                        limelightPosition.lastSingleTag, turnRate);
                if (!limelightPosition.lastHeadingFromTags) {
                    // The heading is just the odometry's own, so it can't correct anything
                    headingVariance = 1e6;
                }
                updateTilt();
                if (tilted && limelightPose != null) {
                    limelightPose = null;
                    rowWhy = String.format(java.util.Locale.US, "tilt %.1f deg", tiltDeg);
                }
            }
        }
        long limelightDoneNanos = System.nanoTime();
        maxLimelightMs = Math.max(maxLimelightMs, (limelightDoneNanos - now) / 1e6);
        updateSlip(deltaTimeSeconds);
        long slipDoneNanos = System.nanoTime();
        maxSlipMs = Math.max(maxSlipMs, (slipDoneNanos - limelightDoneNanos) / 1e6);
        if (tilted && deltaTimeSeconds > 0) {
            positionFilter.addUncertainty(TILT_VARIANCE_PER_SECOND * deltaTimeSeconds, 0);
        }

        if (relocalizing && limelightPose != null) {
            rowUsed++;
            addRelocalizeSample(limelightPose);
            // The old estimate is not trusted while relocalizing, the Limelight samples replace it
            limelightPose = null;
        }
        KalmanPositionFilter.FieldPosition position = positionFilter.update(
                pinpointX, pinpointY, pinpointHeading, limelightPose, latency, positionVariance, headingVariance,
                deltaTimeSeconds);
        if (limelightPose != null) {
            int result = positionFilter.getLastLimelightResult();
            if (result == KalmanPositionFilter.LIMELIGHT_USED || result == KalmanPositionFilter.LIMELIGHT_RESET) {
                rowUsed++;
            } else if (result == KalmanPositionFilter.LIMELIGHT_REJECTED) {
                rowWhy = "outlier";
            }
            if (result == KalmanPositionFilter.LIMELIGHT_USED || result == KalmanPositionFilter.LIMELIGHT_REJECTED) {
                rowErrX += positionFilter.getLastResidualX();
                rowErrY += positionFilter.getLastResidualY();
                rowErrDistance += limelightPosition.lastTagDistanceInches;
                rowErrCount++;
                if (limelightPosition.lastHeadingFromTags) {
                    rowErrHeading += Math.toDegrees(positionFilter.getLastResidualHeading());
                    rowErrHeadingCount++;
                }
            }
        }
        if (limelight != null) {
            rowResults += limelight.takeNewResults();
        }
        if (!relocalizing && relocalizeCount > 0) {
            // A relocalize just finished, use the moved estimate this loop
            relocalizeCount = 0;
            position = positionFilter.getPosition();
        }
        updateVelocity(position.headingRadians, deltaTimeSeconds);
        maxFilterMs = Math.max(maxFilterMs, (System.nanoTime() - slipDoneNanos) / 1e6);
        return position;
    }

    // Why calculatePosition gave no pose for the frame it just solved, for the log
    private String positionFailReason() {
        calculatePosition c = limelightPosition;
        switch (c.lastFailCode) {
            case 0: return "no tag list";
            case 1: return "no tags";
            case 2:
                if (c.lastOtherIdTags >= c.lastTagCount) return "not HIVE ids";
                if (c.lastBadHeightTags > 0) return "camera height off";
                if (c.lastMovingTags > 0) return "CELL moving";
                return "no usable tag";
            case 3: return "heading check";
            default: return "no pose";
        }
    }

    // Collects how far the Limelight says the estimate is off, then moves the estimate by the average
    private void addRelocalizeSample(Pose limelightPose) {
        KalmanPositionFilter.FieldPosition estimate = positionFilter.getPosition();
        relocalizeSumX += limelightPose.x() - estimate.xInches;
        relocalizeSumY += limelightPose.y() - estimate.yInches;
        double headingOffset = limelightPose.heading() - estimate.headingRadians;
        relocalizeSumCos += Math.cos(headingOffset);
        relocalizeSumSin += Math.sin(headingOffset);
        relocalizeCount++;
        if (relocalizeCount >= RELOCALIZE_SAMPLES) {
            double headingShift = RELOCALIZE_HEADING ? Math.atan2(relocalizeSumSin, relocalizeSumCos) : 0;
            positionFilter.shiftEstimate(relocalizeSumX / relocalizeCount, relocalizeSumY / relocalizeCount, headingShift);
            relocalizing = false;
        }
    }

    // Pinpoint velocity turned into the field frame and smoothed, plus a smoothed acceleration
    private void updateVelocity(double fieldHeading, double deltaTimeSeconds) {
        double rotation = fieldHeading - pinpointHeading;
        double cos = Math.cos(rotation);
        double sin = Math.sin(rotation);
        double fieldVx = (pinpointVelX * cos - pinpointVelY * sin) / MM_PER_INCH;
        double fieldVy = (pinpointVelX * sin + pinpointVelY * cos) / MM_PER_INCH;
        // Share of the new reading to use, from this loop's real time, so a slow loop weighs in more
        double velocityBlend = getBlend(deltaTimeSeconds, VELOCITY_SMOOTHING_TIME);
        double accelBlend = getBlend(deltaTimeSeconds, ACCELERATION_SMOOTHING_TIME);
        double newVelX = velX + velocityBlend * (fieldVx - velX);
        double newVelY = velY + velocityBlend * (fieldVy - velY);
        if (deltaTimeSeconds > 1e-3) {
            accelX += accelBlend * ((newVelX - velX) / deltaTimeSeconds - accelX);
            accelY += accelBlend * ((newVelY - velY) / deltaTimeSeconds - accelY);
        }
        turnRate += velocityBlend * (pinpointTurnRate - turnRate);
        velX = newVelX;
        velY = newVelY;
    }

    // The first loop's time includes init, so it is skipped
    private void updateLoopTime(double deltaTimeSeconds, long now) {
        if (firstLoop) {
            firstLoop = false;
            maxLoopWindowStartNanos = now;
            return;
        }
        loopSeconds = deltaTimeSeconds;
        averageLoopSeconds = averageLoopSeconds == 0 ? loopSeconds : averageLoopSeconds + 0.05 * (loopSeconds - averageLoopSeconds);
        maxLoopSeconds = Math.max(maxLoopSeconds, loopSeconds);
        if (now - maxLoopWindowStartNanos >= 1_000_000_000L) {
            shownMaxLoopSeconds = maxLoopSeconds;
            maxLoopSeconds = 0;
            maxLoopWindowStartNanos = now;
        }
    }

    // 0 to 1, how much of a new reading to blend in after this much time for this smoothing time
    private static double getBlend(double deltaTimeSeconds, double smoothingTime) {
        if (smoothingTime <= 0) {
            return 1;
        }
        return 1 - Math.exp(-Math.max(0, deltaTimeSeconds) / smoothingTime);
    }

    // This loop's shot, null without a field position
    public ShotCalculator.Shot getShot() {
        return shot;
    }

    // Hold LT to strafe, StrafeShootTest replaces this
    protected boolean isStrafeHeld() {
        return g1.left_trigger > TRIGGER_PRESSED;
    }

    // Hold RT to aim (and auto shoot). The Cayden teleop also aims after a dpad drive to a shoot spot
    protected boolean isAimHeld() {
        return g1.right_trigger > TRIGGER_PRESSED;
    }

    // Cayden teleop: true = it drives this loop, out = {field x power, field y power, clockwise turn power}. A NaN turn
    // power = the usual turn (the aim while isAimHeld())
    protected boolean updateAutoDrive(KalmanPositionFilter.FieldPosition position, boolean fieldPoseKnown,
                                      double[] out) {
        return false;
    }
    private final double[] autoDriveOut = new double[3];

    // Cayden teleop: changes the driver's field power {x, y} (wall braking) for this loop's clockwise turn power,
    // true if it changed it. Called every hand driving loop, also with no stick
    protected boolean limitManualDrive(KalmanPositionFilter.FieldPosition position, double[] fieldPower,
                                      double rotate) {
        return false;
    }

    // Cayden teleop: clockwise turn power to use instead of none while driving by hand (NaN = none). Called every
    // hand driving loop with a known field pose; allowed = nothing else turns this loop
    protected double manualTurnAssist(KalmanPositionFilter.FieldPosition position, double[] fieldPower,
                                      boolean allowed) {
        return Double.NaN;
    }

    // A measurement of h . (x, y, heading), e.g. a wall gap from touching a wall (KalmanPositionFilter.correctScalar)
    protected void correctPoseScalar(double hX, double hY, double hHeading, double residual, double variance) {
        positionFilter.correctScalar(hX, hY, hHeading, residual, variance);
    }

    protected double getPoseScalarVariance(double hX, double hY, double hHeading) {
        return positionFilter.getScalarVariance(hX, hY, hHeading);
    }

    // g1 x switches the right bumper between intake only and intake or back. Cayden teleop: always intake or back
    protected boolean travelToggleEnabled() {
        return true;
    }

    // g1 left bumper turns the intake to the nearest flower. Cayden teleop turns it off (left bumper intakes there)
    protected boolean flowerTurnEnabled() {
        return true;
    }
    private final double[] manualField = new double[2];

    // X on the strafe line to sit at instead of strafing back and forth, NaN to strafe (tests override this)
    protected double getStrafeHoldX() { return Double.NaN; }

    // g1 no longer runs the transfer, only tests that replace this (StrafeShootTest) shoot with it
    protected boolean isShootHeld() {
        return false;
    }

    // The tests (StrafeShootTest, ShootTestButtonMap) turn auto shoot off, so they work as before
    protected boolean isAutoShootAllowed() {
        return true;
    }

    // Auto shoot mode, RT or LT held, the flywheel not on the spin up ramp, and a ball fed now would go in with room
    // to spare (AutoShootCheck). Never while g1 isn't aiming, even at a g2 preset RPM and pointed at the HIVE
    private boolean isAutoShootReady(double targetRPM) {
        if (!autoShootMode || !isAutoShootAllowed() || !lastAiming) {
            // Clears the last results
            shootCheck.isReady(null, false, 0, 0, 0, 0, 0, 0, 0, 0, red, 0, 0, false, 0);
            return false;
        }
        KalmanPositionFilter.FieldPosition p = lastPosition;
        boolean inVolley = System.nanoTime() / 1e9 - lastShotSeconds <= FEED_LEAD_AFTER_SHOT_SECONDS;
        shootCheck.rpmLeadTime = inVolley ? FEED_LEAD_TIME : Double.NaN;
        shootCheck.inVolley = useVolleyFeed() && lastShots > pressStartShots
                && System.nanoTime() / 1e9 - lastShotSeconds <= VOLLEY_FEED_SECONDS;
        boolean ready = shootCheck.isReady(shot, true,
                p != null ? p.xInches : Double.NaN, p != null ? p.yInches : Double.NaN,
                p != null ? p.headingRadians : 0, velX, velY, accelX, accelY, turnRate, red,
                robot.getShootRPM(), targetRPM, robot.isShooterRamping(), lastHeadingError);
        double aimRate = shot != null && shot.valid ? shot.headingRate : 0;
        boolean settled = Math.abs(lastHeadingError) <= Math.toRadians(FEED_MAX_AIM_ERROR_DEG)
                && Math.abs(turnRate - aimRate) <= Math.toRadians(FEED_MAX_TURN_RATE_DPS);
        return ready && settled;
    }

    // This loop's simulated gap for a ball fed now and the gap auto shoot needs, inches. NaN when not simulated
    public double getReleaseRPM() { return shootCheck.releaseRPM; }
    public double getSimGap() { return shootCheck.simGap; }
    public double getNeededGap() { return shootCheck.neededGap; }

    public boolean isAutoShootMode() { return autoShootMode; }
    public boolean isAutoFeeding() { return autoFeeding; }

    // Slowest time in each part of getPowers() since the last call, ms: Pinpoint read, position filter (with the
    // Limelight), shot solve. Fills out and starts over, for the teleop log
    private double maxPinpointMs, maxPositionMs, maxAimMs, maxLimelightMs, maxSlipMs, maxFilterMs;
    // RT or LT held with a known field position, so the robot turns to the shot heading
    private boolean lastAiming = false;
    private String lastDriveMode = "";
    public boolean isAiming() { return lastAiming; }
    public void takeSectionMaxMs(double[] out) {
        out[0] = maxPinpointMs;
        out[1] = maxPositionMs;
        out[2] = maxAimMs;
        if (out.length >= 6) {
            out[3] = maxLimelightMs;
            out[4] = maxSlipMs;
            out[5] = maxFilterMs;
        }
        maxPinpointMs = maxPositionMs = maxAimMs = maxLimelightMs = maxSlipMs = maxFilterMs = 0;
    }

    // This loop's values, for StrafeShootTest's log
    public KalmanPositionFilter.FieldPosition getLastPosition() { return lastPosition; }
    // True if this loop solved a new Limelight frame, then getLastLimelightPose() is its pose (null if it had none)
    public boolean isLimelightSolved() { return limelightSolved; }
    public Pose getLastLimelightPose() { return lastLimelightPose; }
    public double getLimelightTagDistance() { return limelightPosition != null ? limelightPosition.lastTagDistanceInches : Double.NaN; }
    public boolean isLimelightSingleTag() { return limelightPosition == null || limelightPosition.lastSingleTag; }
    // Last finite Pinpoint reading as given to the filter (mm, mm, radians)
    public double getPinpointXMm() { return pinpointX; }
    public double getPinpointYMm() { return pinpointY; }
    public double getPinpointHeading() { return pinpointHeading; }
    public double getPositionSigma() { return positionFilter.getPositionSigma(); }
    // For the teleop log row: {results, frames with tags solved, poses used, most tags in a frame}, why the last solved
    // frame wasn't used ("" = none was turned down), then starts over
    public String takeLimelightRow(int[] out) {
        out[0] = rowResults;
        out[1] = rowFrames;
        out[2] = rowUsed;
        out[3] = rowMaxTags;
        String why = rowWhy;
        rowResults = rowFrames = rowUsed = rowMaxTags = 0;
        rowWhy = "";
        return why;
    }
    // For the teleop log row: mean Limelight minus estimate {x in, y in, tag heading minus odometry heading deg, tag
    // distance in} over the row's frames (NaN with none), then starts over
    public void takeLimelightErrorRow(double[] out) {
        out[0] = rowErrCount > 0 ? rowErrX / rowErrCount : Double.NaN;
        out[1] = rowErrCount > 0 ? rowErrY / rowErrCount : Double.NaN;
        out[2] = rowErrHeadingCount > 0 ? rowErrHeading / rowErrHeadingCount : Double.NaN;
        out[3] = rowErrCount > 0 ? rowErrDistance / rowErrCount : Double.NaN;
        rowErrX = rowErrY = rowErrHeading = rowErrDistance = 0;
        rowErrCount = rowErrHeadingCount = 0;
    }
    public boolean isLimelightConnected() { return limelight != null && limelight.isConnected(); }
    public int getLimelightPipeline() { return limelight != null ? limelight.getResultPipeline() : -1; }
    public String getLimelightStatus() { return limelightStatus; }

    // KalmanPositionFilter.LIMELIGHT_NONE, _USED, _REJECTED or _RESET for this loop's pose
    public int getLimelightResult() { return positionFilter.getLastLimelightResult(); }
    // Shot heading minus robot heading, radians
    public double getHeadingError() { return lastHeadingError; }
    public double getVelX() { return velX; }
    public double getVelY() { return velY; }
    public double getTurnRate() { return turnRate; }
    // Log column: what drove the robot this loop (auto = Cayden teleop dpad drive, rb = right bumper turn, blank = hand)
    public String getDriveMode() { return lastDriveMode; }
    // True once on the strafe line and going back and forth
    public boolean isStrafing() { return strafeStage == StrafeStage.STRAFE; }
    public int getShotsCounted() { return lastShots; }
    // ShotCounter dips that didn't count since the last call: {slow sags, under CONFIRM_AMPS, highest amps in those}
    public void takeShotCounterRejects(double[] out) { shotCounter.takeRejected(out); }

    // Shown on the Modes line
    protected String getRPMModeName() {
        if (lastAiming) return "auto";
        if (!presetPicked) return String.format(Locale.US, "smart %.0f", lastSmartRPM);
        return String.format(Locale.US, "preset %s %.0f", PRESET_NAMES[presetDir], presetRPM());
    }

    // This preset's RPM, read each loop so Dashboard changes count right away
    private double presetRPM() {
        switch (presetDir) {
            case PRESET_DOWN: return PRESET_DOWN_RPM;
            case PRESET_LEFT: return PRESET_LEFT_RPM;
            case PRESET_UP: return PRESET_UP_RPM;
            default: return PRESET_RIGHT_RPM;
        }
    }

    // Aiming: always the automatic RPM, or with no valid shot the last valid shot's RPM (FIXED_RPM if there was none
    // yet), and auto shoot is off then. Not aiming: g2's preset, or the smart RPM when none was picked.
    // ShootTestButtonMap replaces this
    protected double getShooterRPM() {
        boolean valid = shot != null && shot.valid;
        if (valid) {
            lastValidRPM = shot.rpm;
        }
        rpmFallback = false;
        if (!lastAiming) {
            return presetPicked ? presetRPM() : smartRPM();
        }
        presetPicked = false;
        if (valid) {
            return shot.rpm;
        }
        rpmFallback = true;
        return Double.isNaN(lastValidRPM) ? FIXED_RPM : lastValidRPM;
    }
    // Standing RPM SMART_RPM_LOOKAHEAD s ahead, between SMART_RPM_MIN and SMART_RPM_MAX. PRESET_RIGHT_RPM without a
    // field position
    private double smartRPM() {
        KalmanPositionFilter.FieldPosition p = lastPosition;
        if (p == null || !positionFilter.hasFieldPose()) {
            lastSmartRPM = PRESET_RIGHT_RPM;
            return lastSmartRPM;
        }
        double lo = 10, hi = 134;
        double x = Math.max(lo, Math.min(hi, p.xInches + velX * SMART_RPM_LOOKAHEAD));
        double y = Math.max(lo, Math.min(hi, p.yInches + velY * SMART_RPM_LOOKAHEAD));
        double cellX = 72 + (red ? -ShotCalculator.HIVE_X_FROM_CENTER : ShotCalculator.HIVE_X_FROM_CENTER);
        double cellY = 72 + (y >= 72 ? 1 : -1) * ShotCalculator.CELL_Y_FROM_CENTER;
        double heading = Math.atan2(cellY - y, cellX - x) + ShotCalculator.PEDRO_HEADING_OFFSET;
        ShotCalculator.Shot s = ShotCalculator.solve(x, y, heading, 0, 0, 0, 0, 0, red, false);
        if (s != null && s.valid) {
            lastSmartRPM = Math.max(SMART_RPM_MIN, Math.min(SMART_RPM_MAX, s.rpm));
        }
        return lastSmartRPM;
    }
    private double lastSmartRPM = PRESET_RIGHT_RPM;
    private boolean presetPicked = false;

    // RPM of the last valid shot, NaN before the first. rpmFallback = this loop's RPM is a fallback, no auto shoot
    private double lastValidRPM = Double.NaN;
    private boolean rpmFallback = false;

    // ShootTestButtonMap uses g2's dpad left / right for the RPM, so it turns the hand count buttons off (also g2 y's
    // transfer quarter turn)
    protected boolean ballCountButtonsEnabled() {
        return true;
    }

    public int getBallCount() {
        return ballCounter.getCount();
    }

    // Counts shots on this loop's readings and updates the count. Balls in only come from g2's buttons
    private void updateBallCount(double targetRPM, double transferPower) {
        double now = System.nanoTime() / 1e9;
        int ballsShot = 0;
        if (COUNT_SHOTS) {
            // Only while the transfer feeds forward, atSpeed false also keeps the next dip from counting
            if (transferPower > 0) {
                lastFeedTime = now;
            }
            boolean feeding = now - lastFeedTime <= COUNT_AFTER_FEED_SECONDS && !robot.isShooterRamping();
            // Aim error goes in so the tags file has it at the ball's dip, not only at the 10 a second log rows
            double aimErrDeg = shot != null && shot.valid ? Math.toDegrees(lastHeadingError) : Double.NaN;
            shotCounter.update(robot.getShootRPM(), targetRPM, now, feeding, aimErrDeg);
            int shots = shotCounter.getShots();
            ballsShot = shots - lastShots;
            lastShots = shots;
        }
        if (ballsShot > 0) {
            lastShotSeconds = now;
            // Every detected shot is recorded, even when the ball count is already 0 (it can't go lower)
            double t = Double.isNaN(logClock) ? now : logClock;
            // rpm / target = at the count (already in the dip). pre / pre_target = mean just before the dip,
            // aim = aim error at the dip start (deg), dip_ago = seconds from the dip start to the count,
            // readings = every flywheel reading in the last SHOT_READINGS_SECONDS as <seconds before the count>:<rpm>
            tagEvents.append(String.format(Locale.US,
                    "%.3f,shot,rpm %.0f target %.0f pre %.1f pre_target %.1f aim %.2f dip_ago %.3f readings %s,%d,%d\n",
                    t, robot.getShootRPM(), targetRPM, shotCounter.getShotPreRpm(), shotCounter.getShotPreTarget(),
                    shotCounter.getShotAngle(), now - shotCounter.getShotDipTime(),
                    shotCounter.recentReadings(SHOT_READINGS_SECONDS), lastShots,
                    ballCounter.getCount()));
        }
        boolean buttons = ballCountButtonsEnabled();
        ballCounter.update(ballsShot, false, false, buttons && g2Empty);
        telemetry.addData("Balls", "%d%s, shots counted %d", ballCounter.getCount(),
                ballCounter.isCapRemoved() ? " (no limit)" : "", lastShots);
        if (tagShots) {
            if (pendingDirection != 0) {
                telemetry.addData("Tag", "%s ... x a little / y rim-4 in / b 4-8 in / a 8+ in",
                        directionName(pendingDirection));
            } else if (tagCount > 0) {
                telemetry.addData("Last tag", "%d: %s", tagCount, lastTagText);
            }
        }
    }

    // {shooter RPM, intake power, transfer power, flower (1 = down)}, call after getPowers(), refills the same array
    public double[] getState() {
        double[] vals = state;
        vals[2] = 0;
        vals[3] = 0;
        vals[0] = getShooterRPM();

        // In auto shoot mode RT / LT shoot once ready (transfer plus intake to push the balls through), unless g2
        // holds left bumper. The tests shoot with isShootHeld()
        boolean autoMode = autoShootMode && isAutoShootAllowed();
        boolean ready = autoMode && !g2.left_bumper && isAutoShootReady(vals[0]) && !rpmFallback;
        // Right after a counted ball the transfer keeps going (FEED_BRIDGE_SECONDS), the next ball isn't out yet
        boolean bridging = !ready && autoMode && autoFeeding && !g2.left_bumper && !rpmFallback && lastAiming
                && shot != null
                && shot.valid && !shootCheck.noShotBlocked
                && System.nanoTime() / 1e9 - lastShotSeconds <= FEED_BRIDGE_SECONDS;
        // Stop feeding once BALLS_PER_PRESS balls are counted in one g1 RT / LT press, let go and press again to restart.
        // A new press only counts after both triggers were let go for PRESS_RELEASE_SECONDS (controller flicker)
        boolean g1ShootHeld = isAimHeld() || g1.left_trigger > TRIGGER_PRESSED;
        double pressNow = System.nanoTime() / 1e9;
        if (g1ShootHeld && !pressTriggerLast && pressNow - triggerReleasedAt >= PRESS_RELEASE_SECONDS) {
            pressStartShots = lastShots;
        } else if (!g1ShootHeld && pressTriggerLast) {
            triggerReleasedAt = pressNow;
        }
        pressTriggerLast = g1ShootHeld;
        boolean pressDone = g1ShootHeld && lastShots - pressStartShots >= BALLS_PER_PRESS;
        if (pressDone) {
            ready = false;
            bridging = false;
            telemetry.addData("Auto shoot", "%d balls shot, let go of the trigger to shoot again", BALLS_PER_PRESS);
        }
        autoFeeding = ready || bridging;
        boolean shooting = (isShootHeld() && !pressDone) || autoFeeding;
        if (debugTelemetry && Double.isFinite(shootCheck.simGap)) {
            telemetry.addData("Auto shoot", "ball now %.1f in, needs %.1f (best %.1f), rpm at release %.0f%s",
                    shootCheck.simGap, shootCheck.neededGap, shot.clearance, shootCheck.releaseRPM,
                    autoFeeding ? ", FEEDING" : "");
        }
        if (shootCheck.noShotBlocked) {
            // Shown in matches too: the driver should move, the robot won't shoot from here
            telemetry.addData("Auto shoot", "NO SHOT from here (model gap %.1f in), move", shot.clearance);
        }

        // g2: a = transfer and intake back, then left bumper = hold (no shooting), then right bumper = shoot
        boolean transferStep = false;
        boolean reversing = g2.a && !transferBackBlocked;
        if (reversing) {
            vals[2] = -SHOOT_TRANSFER_POWER;
            shooting = false;
        } else if (g2.left_bumper) {
            shooting = false;
        } else if (g2.right_bumper && rbAllowed()) {
            vals[2] = SHOOT_TRANSFER_POWER;
        } else if (shooting) {
            vals[2] = SHOOT_TRANSFER_POWER;
        } else if (System.nanoTime() < transferStepEndNanos) {
            // g2 y quarter turn
            vals[2] = SHOOT_TRANSFER_POWER;
            transferStep = true;
        }

        updateBallCount(vals[0], vals[2]);
        if (reversing) {
            // g2 a: the intake always runs backwards with the transfer, whatever else is held
            vals[1] = REVERSE_INTAKE_POWER;
        } else if (transferStep) {
            // g2 y preload: intake always full, the triggers don't change it
            vals[1] = SHOOT_INTAKE_POWER;
        } else if (vals[2] != 0) {
            // Transfer spinning: intake runs full by itself, g2 LT = stopped. RT wins over LT
            if (g2.left_trigger > INTAKE_TRIGGER_PRESSED && g2.right_trigger <= INTAKE_TRIGGER_PRESSED) {
                vals[1] = 0;
            } else {
                vals[1] = SHOOT_INTAKE_POWER;
            }
        } else {
            // Low intake power while g1 holds either trigger
            boolean slowIntake = isAimHeld() || g1.left_trigger > TRIGGER_PRESSED;
            vals[1] = getFixedIntakePower(slowIntake);
        }
        // Hold x to lower the flower
        if (isFlowerHeld()) {
            vals[3] = 1;
        }
        return vals;
    }

    // g2 triggers, fixed powers instead of scaling with how far they're pressed. Right trigger wins over left
    private double getFixedIntakePower(boolean slow) {
        if (g2.right_trigger > INTAKE_TRIGGER_PRESSED) {
            return slow ? INTAKE_WITH_TRANSFER_POWER : INTAKE_POWER;
        }
        if (g2.left_trigger > INTAKE_TRIGGER_PRESSED) {
            return g2.left_trigger >= OUTTAKE_FULL_TRIGGER ? OUTTAKE_FULL_POWER : OUTTAKE_LIGHT_POWER;
        }
        return 0;
    }

    // g2 x, unless this press of x ended a shot tag. The shooting tests use x to tag balls, so they turn it off
    protected boolean isFlowerHeld() {
        return g2.x && !flowerBlocked;
    }

    // g2 b (switches the auto park spot), unless this press of b ended a shot tag. The shooting tests use b to tag
    // balls, so they turn it off
    protected boolean isG2BHeld() {
        return g2.b && !bBlocked;
    }

    // Cayden teleop: g2 stick clicks start drives, so the left one doesn't set the ball count to 0, a right stick preset only counts when the stick comes back without a click, and the left stick
    // "in" tag too. Return a constant
    protected boolean g2StickDrivesEnabled() {
        return false;
    }

    // ---------------- g2 buttons and shot tags ----------------
    // A dpad direction waits this long for x / y / b / a before it's dropped, seconds
    public static double TAG_TIMEOUT = 3;
    // g2 right stick past this far in a direction = that preset RPM, back under STICK_REARM before the next
    // (sticks read -1 to 1 per axis; a full push at 45 deg reads about 0.7, so 0.7 still counts it)
    public static double RPM_STICK = 0.7;
    // g2 left stick past this far left = tag "in". It has to come back past STICK_REARM before it counts again
    public static double IN_STICK = 0.7;
    public static double STICK_REARM = 0.5;
    private boolean inStickDown = false;
    private boolean rpmStickDown = false;
    // When the right stick last came back to center, seconds
    private double rpmStickReleased = Double.NEGATIVE_INFINITY;
    // Seconds after the right stick comes back to center before another preset push counts
    public static double RPM_STICK_LOCKOUT = 0.25;
    // g2's preset, dropped (back to the smart RPM) when g1 aims
    private static final int PRESET_RIGHT = 0, PRESET_DOWN = 1, PRESET_LEFT = 2, PRESET_UP = 3;
    private static final String[] PRESET_NAMES = {"right", "down", "left", "up"};
    private int presetDir = PRESET_RIGHT;
    // True (non-match teleops) = g2 dpad starts a shot tag, then x / y / b / a give how far off it was instead of
    // their normal use. Every press is logged in getTagEvents()
    public boolean tagShots = false;
    private static final String[] G2_BUTTONS = {"dpad_up", "dpad_down", "dpad_left", "dpad_right", "x", "y", "b", "a"};
    private static final String[] TAG_SIZES = {"a little (in)", "rim to 4 in", "4-8 in", "8+ in"};
    private final boolean[] g2Last = new boolean[G2_BUTTONS.length];
    // This loop's normal press (not used for a tag)
    private boolean g2Empty;
    // x ended a tag: the flower stays up until x is let go
    private boolean flowerBlocked = false;
    // Same for a and the transfer back, and b and the park spot switch
    private boolean transferBackBlocked = false;
    private boolean bBlocked = false;
    // Shots counted when the current g1 RT / LT press started, for BALLS_PER_PRESS
    private boolean pressTriggerLast = false;
    private int pressStartShots = 0;
    // When both g1 triggers were last let go, seconds
    private double triggerReleasedAt = Double.NEGATIVE_INFINITY;

    // The next RT / LT press (or Cayden teleop aim hold) starts a new BALLS_PER_PRESS count even right after a release
    protected void startNewShootPress() {
        pressTriggerLast = false;
        triggerReleasedAt = Double.NEGATIVE_INFINITY;
    }
    private int pendingDirection = 0;
    private double pendingSince = 0;
    private int tagCount = 0;
    private String lastTagText = "";
    private double logClock = Double.NaN;
    private final StringBuilder tagEvents = new StringBuilder("time_s,kind,what,shots_counted,balls\n");

    // Time for the tag log, seconds (the teleop log's clock). Without it, time since the op mode started
    public void setLogClock(double seconds) { logClock = seconds; }
    public String getTagEvents() { return tagEvents.toString(); }
    public int getTagCount() { return tagCount; }

    // Reads g2's dpad and x / y / b / a once a loop with its own press detection (the SDK's ...WasPressed() keeps a
    // press until it's read, so a press used for a tag would still fire later). Dpad only starts a tag now
    private void readG2Buttons() {
        double now = Double.isNaN(logClock) ? System.nanoTime() / 1e9 : logClock;
        boolean[] b = {g2.dpad_up, g2.dpad_down, g2.dpad_left, g2.dpad_right, g2.x, g2.y, g2.b, g2.a};
        g2Empty = false;
        for (int i = 0; i < b.length; i++) {
            boolean pressed = b[i] && !g2Last[i];
            if (tagShots && b[i] != g2Last[i]) {
                tagEvents.append(String.format(Locale.US, "%.3f,%s,%s,%d,%d\n", now, pressed ? "press" : "release",
                        G2_BUTTONS[i], lastShots, ballCounter.getCount()));
            }
            g2Last[i] = b[i];
            if (!pressed) {
                continue;
            }
            if (i < 4) {
                if (tagShots) {
                    pendingDirection |= 1 << i;
                    pendingSince = now;
                }
            } else if (tagShots && pendingDirection != 0) {
                // Ends the tag, not its normal use. No commas, it goes in a CSV column
                String text = directionName(pendingDirection) + " - " + TAG_SIZES[i - 4];
                tagCount++;
                lastTagText = text;
                tagEvents.append(String.format(Locale.US, "%.3f,tag,%s,%d,%d\n", now, text, lastShots,
                        ballCounter.getCount()));
                pendingDirection = 0;
                if (i == 4) {
                    flowerBlocked = true;
                } else if (i == 6) {
                    bBlocked = true;
                } else if (i == 7) {
                    transferBackBlocked = true;
                }
            } else if (i == 5 && ballCountButtonsEnabled()) {
                // y was the ball count +1, now a quarter turn of the transfer
                transferStepEndNanos = System.nanoTime() + (long) (TRANSFER_STEP_SECONDS * 1e9);
            }
        }
        if (pendingDirection != 0 && now - pendingSince > TAG_TIMEOUT) {
            tagEvents.append(String.format(Locale.US, "%.3f,timeout,%s,%d,%d\n", now, directionName(pendingDirection),
                    lastShots, ballCounter.getCount()));
            pendingDirection = 0;
        }
        if (!g2.x) {
            flowerBlocked = false;
        }
        if (!g2.a) {
            transferBackBlocked = false;
        }
        if (!g2.b) {
            bBlocked = false;
        }
        boolean stickDrives = g2StickDrivesEnabled();
        // Left stick all the way left = the ball went in (drops a direction being pressed, it was a mistake).
        // Cayden teleop: counted when the stick comes back, and not if the stick was clicked on the way (a drive)
        if (!inStickDown && g2.left_stick_x < -IN_STICK) {
            inStickDown = true;
            inStickClicked = g2.left_stick_button || now - leftClickSeconds < STICK_CLICK_GRACE;
            if (tagShots && !stickDrives) {
                tagStickIn(now);
            }
        } else if (inStickDown && g2.left_stick_x > -STICK_REARM) {
            inStickDown = false;
            if (tagShots && stickDrives && !inStickClicked) {
                tagStickIn(now);
            }
            if (tagShots && (!stickDrives || !inStickClicked)) {
                tagEvents.append(String.format(Locale.US, "%.3f,release,stick_left,%d,%d\n", now, lastShots,
                        ballCounter.getCount()));
            }
        }
        if (g2.left_stick_button) {
            leftClickSeconds = now;
            if (inStickDown) {
                inStickClicked = true;
            }
        }
        // Left stick click sets the ball count to 0 (Cayden teleop: a drive instead)
        if (g2.left_stick_button && !emptyButtonLast && !stickDrives) {
            g2Empty = true;
        }
        emptyButtonLast = g2.left_stick_button;
        // Right stick picks a preset RPM, only while g1 isn't aiming. Once per push: holding it through an aim
        // doesn't bring the preset back. Stick up is negative
        // After a push it has to come back under STICK_REARM, then RPM_STICK_LOCKOUT must pass before the next push
        // counts, so the stick springing back past center doesn't pick the opposite preset.
        // Cayden teleop: picked when the stick comes back, and not if it was clicked during the push (a drive)
        double sx = g2.right_stick_x, sy = g2.right_stick_y;
        double stick = Math.max(Math.abs(sx), Math.abs(sy));
        double stickNow = System.nanoTime() / 1e9;
        if (g2.right_stick_button) {
            rightClickSeconds = stickNow;
            if (rpmStickDown) {
                rpmStickClicked = true;
            }
        }
        if (rpmStickDown) {
            if (stick < STICK_REARM) {
                rpmStickDown = false;
                rpmStickReleased = stickNow;
                if (stickDrives && !rpmStickClicked) {
                    boolean side = pushedPreset == PRESET_LEFT || pushedPreset == PRESET_RIGHT;
                    if (!side || !rightStickSidePush(pushedPreset == PRESET_RIGHT)) {
                        pickPreset(pushedPreset);
                    }
                }
            }
        } else if (stick > RPM_STICK && stickNow - rpmStickReleased >= RPM_STICK_LOCKOUT) {
            rpmStickDown = true;
            rpmStickClicked = g2.right_stick_button || stickNow - rightClickSeconds < STICK_CLICK_GRACE;
            if (Math.abs(sy) >= Math.abs(sx)) {
                pushedPreset = sy < 0 ? PRESET_UP : PRESET_DOWN;
            } else {
                pushedPreset = sx > 0 ? PRESET_RIGHT : PRESET_LEFT;
            }
            if (!stickDrives) {
                pickPreset(pushedPreset);
            }
        }
    }

    // Cayden teleop: g2 right stick left / right (let go without a click) is used here instead of a preset. True = used
    protected boolean rightStickSidePush(boolean right) {
        return false;
    }

    // A click this soon before a stick push still counts as part of it, seconds
    public static double STICK_CLICK_GRACE = 0.3;
    private boolean inStickClicked = false, rpmStickClicked = false;
    private double leftClickSeconds = Double.NEGATIVE_INFINITY, rightClickSeconds = Double.NEGATIVE_INFINITY;
    private int pushedPreset = PRESET_RIGHT;

    // g2 right stick preset, only while g1 isn't aiming
    private void pickPreset(int dir) {
        if (!lastAiming) {
            presetDir = dir;
            presetPicked = true;
        }
    }

    // Shot tag "in" from the g2 left stick
    private void tagStickIn(double now) {
        tagEvents.append(String.format(Locale.US, "%.3f,press,stick_left,%d,%d\n", now, lastShots,
                ballCounter.getCount()));
        tagCount++;
        lastTagText = "in";
        tagEvents.append(String.format(Locale.US, "%.3f,tag,in%s,%d,%d\n", now,
                pendingDirection != 0 ? " (dropped " + directionName(pendingDirection) + ")" : "",
                lastShots, ballCounter.getCount()));
        pendingDirection = 0;
    }

    // long / short then left / right, joined with spaces
    private static String directionName(int bits) {
        StringBuilder s = new StringBuilder();
        if ((bits & 1) != 0) s.append("long ");
        if ((bits & 2) != 0) s.append("short ");
        if ((bits & 4) != 0) s.append("left ");
        if ((bits & 8) != 0) s.append("right ");
        return s.toString().trim();
    }
}
