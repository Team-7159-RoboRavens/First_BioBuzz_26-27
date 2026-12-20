package org.firstinspires.ftc.teamcode.ButtonMaps;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Shooter.SweepShotConfig;
import org.firstinspires.ftc.teamcode.Autonomous.CornerParkBase;
import org.firstinspires.ftc.teamcode.Autonomous.SimpleParkBase;
import org.firstinspires.ftc.teamcode.Autonomous.ThreeCycleBlueBase;
import org.firstinspires.ftc.teamcode.Autonomous.ThreeCycleRedBase;
import org.firstinspires.ftc.teamcode.Localization.KalmanPositionFilter;
import org.firstinspires.ftc.teamcode.Localization.WallContact;
import org.firstinspires.ftc.teamcode.AutoPreload;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Shooter.ShotCalculator;

// WorkingBotButtonMap plus (Cayden teleop only):
// g1 dpad up / down / left / right = drive to the flower on that wall (driver's view from behind the park wall), the
//   flower lowers just before the spot in front of it, then on in without stopping, one shake, intake on until the
//   driver moves.
// g1 dpad up-left / up-right = drive to the auto volley 1 spot on that side, down-left / down-right = the closest
//   good shoot spot on that side. Then aims and auto shoots like RT held until the driver moves.
// g1 a = drive to the same spot mirrored across the HIVE's tipping axis (y = 72). Drives go under the HIVE's middle
//   (UNDER_HIVE) or round it, whichever is faster.
// Any g1 stick, trigger or right bumper ends a dpad / a drive, a new press replaces it.
// g1 left bumper or left stick button = intake in (no flower turn in this teleop). Right bumper always turns the
//   intake or the back, whichever is closer: a fast turn that stops a little short, see RB_.
// Driving by hand brakes for the field walls (not the HIVE) but always creeps on into a wall it is pushed toward, and
// turning by hand next to a wall pushes off it just enough for the corners to clear, then back. See the wall braking
// settings. g1 y turns this on / off (starts as WALL_BRAKE). Driving into a corner it turns to face the end wall with
// the intake, side kept on the wall it slides along (CORNER_); g1 x turns that on / off (off with g1 y too).
// Pushing into a wall corrects the pose and learns where that wall is (WallContact)
// g2 right stick click = drive to a flower: the one the stick points at (like g1's dpad), or the nearest one with the
//   stick centered. g2 left stick click with the stick on a diagonal = that g1 dpad diagonal's shoot spot drive.
//   While g2 keeps that stick off center, g1 can't take the drive over.
// g2 dpad = the same drives as g1's dpad (one button = flower, diagonal = shoot spot). Starts even while g1 drives,
//   and g1 can't take it over while g2 holds the dpad. No shot tags in this teleop (TeleOpWorkingBot)
// Auto park (also ParkButtonMap, the match and working bot teleops): turned on at init with dpad right (g1 or g2),
// dpad left = off. Drives to the left park spot (g2 b switches left / right) so it stops PARK_STOP_EARLY before the
// end of teleop. g1 can't take it over; it never starts or goes on while g2 b is held or g2 holds a stick drive, and
// once it no longer has time it doesn't try.
// Cayden teleop only: g2 left stick left / right (let go without a click) = left / right park spot, held down = no
// auto park while held (like g2 b). g2 right stick left = auto preload on, right = off (AutoPreload), instead of
// those two RPM presets (up / down still are presets)
public class CaydenButtonMap extends WorkingBotButtonMap {
    // ---------------- Tuning: dpad drives ----------------
    public static double DRIVE_MAX_POWER = 1.0;
    // Top speed at full power forward and sideways, in/s, and the stopping distance d = linear v + quadratic v^2
    // (Pedro's tuned values in Constants, braking from full speed)
    public static double SPEED_FORWARD = 65.4;
    public static double SPEED_STRAFE = 45;
    public static double BRAKE_LINEAR_FORWARD = 0.106;
    public static double BRAKE_LINEAR_STRAFE = 0.087;
    public static double BRAKE_QUADRATIC_FORWARD = 0.00147;
    public static double BRAKE_QUADRATIC_STRAFE = 0.00138;
    // Power per in/s the robot is slower than the speed it should have, and per in/s faster (brakes with reverse
    // power). 2026-12-14 trial: with 0.01 both ways it still pushed forward while it should brake, so it overshot
    // 2026-12-14 (driver: brake harder): 0.03 -> 0.06, full reverse once ~17 in/s too fast
    public static double DRIVE_SPEED_KP = 0.01;
    public static double DRIVE_BRAKE_KP = 0.06;
    // Drives plan to stop in this share of the coast stopping distance (reverse power brakes harder than coasting),
    // so they stay fast for longer. 1 = coast distance. Raise it if drives overshoot the end
    public static double DRIVE_BRAKE_SCALE = 0.7;
    // Loop and reading delay, seconds of travel taken off the stopping distance
    public static double DRIVE_LATENCY = 0.05;
    // Drives toward the point this far ahead on the path, inches
    public static double DRIVE_LOOKAHEAD = 8;
    // Last inches to the end: power per inch off and per in/s, and the least power that still moves it
    public static double DRIVE_SETTLE_DISTANCE = 3;
    public static double DRIVE_POSITION_KP = 0.12;
    public static double DRIVE_DAMPING = 0.008;
    public static double DRIVE_MIN_POWER = 0.07;
    // There once this close, this slow and this close to the end heading
    public static double DRIVE_END_TOLERANCE = 1.0;
    public static double DRIVE_END_SPEED = 4;
    public static double DRIVE_END_HEADING_DEG = 4;
    // True = paths at least this long turn to drive front or back first, then turn to the end heading from this
    // share of the path on (like the autos). 2026-12-14 trial: around the HIVE the travel heading kept moving (one
    // drive spun 260 deg and back), and the late turn out took all the power so it couldn't brake and overshot.
    // False = turns to the end heading spread over the whole drive
    public static boolean FACE_TRAVEL = false;
    public static double FACE_TRAVEL_MIN_LENGTH = 30;
    public static double TURN_OUT_START = 0.7;
    // Turn tolerance on the way, degrees
    public static double DRIVE_TURN_TOLERANCE_DEG = 1;
    // Turn on the way: done turning this many inches before the end, the time left counted at the speed now (at
    // least DRIVE_TURN_REF_SPEED in/s), turning at least DRIVE_TURN_MIN_DPS while far off. Slows to stop at
    // DRIVE_TURN_DECEL_DPS2 (or AIM_RATE_PER_DEG close in), at most DRIVE_TURN_MAX_DPS
    public static double DRIVE_TURN_DONE_BEFORE = 4;
    public static double DRIVE_TURN_REF_SPEED = 30;
    public static double DRIVE_TURN_MIN_DPS = 30;
    public static double DRIVE_TURN_DECEL_DPS2 = 250;
    public static double DRIVE_TURN_MAX_DPS = 270;
    // Most turn power while more than DRIVE_SETTLE_DISTANCE from the end, so the drive keeps power to brake
    public static double DRIVE_TURN_MAX_POWER = 0.5;
    // True = the heading along the way is planned when a drive starts (planHeading): which way to turn and where,
    // for the least time. So it turns while slow at the ends and drives front or back first where it is fast, and
    // keeps the robot (flower included) HIVE_CORNER_CLEARANCE off the HIVE base corners. 2026-12-18 logs: the even
    // turn the short way had the robot sideways mid-drive at full speed (strafe more than forward on most long
    // drives), and turned it across the passage under the HIVE, where a front corner hit the base.
    // False = the even turn the short way (also used when the end heading is free)
    public static boolean PLAN_HEADING = true;
    // Plan steps: path inches and heading degrees. Turns of up to 360 deg either way are tried
    public static double PLAN_STEP = 3;
    public static double PLAN_HEADING_STEP_DEG = 5;
    // Follows the plan's heading this many seconds ahead of where it is (at least DRIVE_TURN_REF_SPEED x it while slow)
    public static double PLAN_LEAD = 0.2;
    // Seconds added per inch inside HIVE_CORNER_CLEARANCE, so a heading that hits only wins when nothing else clears
    public static double PLAN_CORNER_PENALTY = 5;
    // A path gives up after this many seconds plus its length / this speed
    public static double DRIVE_TIMEOUT_BASE = 1.5;
    public static double DRIVE_TIMEOUT_SPEED = 25;
    // A dpad combination has to stay this long before it drives, so a diagonal isn't taken as its first button
    public static double DPAD_SETTLE_SECONDS = 0.06;
    // Sideways acceleration allowed on the curves around the HIVE, in/s^2 (sets the speed there)
    public static double DRIVE_CURVE_ACCEL = 150;
    // Left bumper mirror drive: no drive if the spot is this close to the robot. It ends at any heading unless the
    // spot is this close to a wall (robot corner 13.6 in from the center), then at the mirrored heading
    public static double MIRROR_MIN_DISTANCE = 4;
    public static double MIRROR_FREE_HEADING_MARGIN = 14;

    // ---------------- Tuning: right bumper turn (intake or back toward the drive direction) ----------------
    // 2026-12-14 log: the aim controller turned at full power (drive cut to 0, 27 -> 2 in/s) and only eased off by a
    // little when too fast, so it coasted 15-30 deg past. Now: this much turn power (the drive keeps the rest), cut
    // to 0 once the coast at the measured rate would get within RB_UNDERSHOOT_DEG. The heading doesn't need to be exact
    public static double RB_TURN_POWER = 0.8;
    // Coast deceleration with no turn power (log: 640-750 deg/s^2 from 140-190 deg/s, lower = stops earlier), the
    // loop and reading delay, and how far short it aims to stop
    public static double RB_COAST_DECEL_DPS2 = 550;
    public static double RB_LATENCY = 0.06;
    public static double RB_UNDERSHOOT_DEG = 5;
    // Only starts a turn (again) when the drive direction is this far off, so it doesn't fix small leftovers
    public static double RB_START_DEG = 15;

    // ---------------- Tuning: keeping clear of the HIVE ----------------
    // HIVE frame from the field CAD (feet included), Pedro inches
    public static double HIVE_MIN_X = 47.2, HIVE_MAX_X = 96.8, HIVE_MIN_Y = 52.7, HIVE_MAX_Y = 91.3;
    // Robot center stays this far out from it (corner 13.6 in from the center, 16.3 with the flower down). Corner
    // curves are made of steps this many degrees. 2026-12-18: 16 -> 18, the flower intake hit the base corners
    public static double HIVE_CLEARANCE = 18;
    public static double HIVE_CURVE_STEP_DEG = 15;
    // Ways around it tried: round corners this much further out (wider = faster corners, longer path), plus sharp
    // square corners. The one with the shortest estimated time wins
    public static double[] HIVE_ROUTE_EXTRA = {0, 6, 12};
    // Acceleration and braking used for that estimate, in/s^2, and how close to a wall a route point may be (center)
    public static double ROUTE_ACCEL = 100;
    public static double ROUTE_DECEL = 150;
    public static double ROUTE_WALL_MARGIN = 14;
    // Passage under the HIVE: paths may go under it with the robot center between these x (any y, any heading).
    // 2026-12-14 logs: the driver drove under it 13 times with the center at x 60-87, so only its two ends are
    // kept clear. A drive that starts in a kept clear part goes straight out of it (into the passage or out from
    // the HIVE, whichever is faster). False = drives around the whole HIVE
    public static boolean UNDER_HIVE = true;
    public static double UNDER_HIVE_MIN_X = 62, UNDER_HIVE_MAX_X = 82;
    // The whole robot (lowered flower included on flower drives) stays this far from the four corners of the HIVE
    // box while the heading is planned (PLAN_HEADING). In the passage that means driving lengthwise near its ends
    public static double HIVE_CORNER_CLEARANCE = 3;

    // ---------------- Tuning: flower pickup ----------------
    // Spot in front of the flower, straight behind the pickup pose. At 6 in the lowered intake is about 6 in short of
    // the flower (same as the autos' FLOWER3_APPROACH_DISTANCE)
    public static double FLOWER_APPROACH_DISTANCE = 6;
    // Lowers this many seconds before it gets to that spot (0.4 s to come down plus a loop), and only once the heading
    // is this close to facing the flower. It drives through that spot and on into the flower without stopping
    // (2026-12-14: was a stop there, then a new drive in); it only slows to stop there if the flower would not be
    // down in time
    public static double FLOWER_LOWER_TIME = 0.45;
    public static double FLOWER_LOWER_MAX_HEADING_DEG = 20;
    // The path comes in straight along the flower's heading from this far behind that spot, so the corner before it
    // is cut before the intake gets there
    public static double FLOWER_LEAD_IN = 6;
    // Driving in (from that spot on): the pickup pose is at the flower, so stopping against it short of the end counts
    // as there
    public static double FLOWER_IN_TIMEOUT = 2.0;
    public static double STALL_DISTANCE = 2.5;
    public static double STALL_SPEED = 2;
    public static double STALL_MIN_TIME = 0.4;
    // 2026-12-19: past the pickup pose (not already stalled there) it keeps driving forward at FLOWER_PRESS_POWER
    // until the pods show it under FLOWER_CONTACT_SPEED for FLOWER_CONTACT_TIME (touching), at most
    // FLOWER_PRESS_TIMEOUT s or FLOWER_PRESS_MAX_TRAVEL in, so a pose that is a little off doesn't leave it short.
    // The shake and the wait after push forward with FLOWER_HOLD_POWER so it stays touching
    public static double FLOWER_PRESS_POWER = 0.3;
    public static double FLOWER_CONTACT_SPEED = 1.5;
    public static double FLOWER_CONTACT_TIME = 0.1;
    public static double FLOWER_PRESS_TIMEOUT = 0.8;
    public static double FLOWER_PRESS_MAX_TRAVEL = 6;
    public static double FLOWER_HOLD_POWER = 0.12;
    // One shake like the autos: this far to the robot's right and back, each move at most this long, power per inch
    public static double SHAKE_DISTANCE = 3;
    public static double SHAKE_MOVE_TIMEOUT = 0.25;
    public static double SHAKE_KP = 0.3;
    // After the driver takes over at a flower, the intake runs and the flower stays down this long (autos' tail)
    public static double FLOWER_TAIL_SECONDS = 0.5;

    // ---------------- Tuning: shoot spots ----------------
    // down-left / down-right: closest spot with the robot center this far from the CELL and at most this far off
    // straight out from it. 12-06 / 12-12 logs: 34-50 in shot distance nearly all in, 55-62 in long, under ~34 in
    // too close. Center distance is about 3 in more than the shot distance
    public static double SHOT_MIN_DISTANCE = 40;
    public static double SHOT_MAX_DISTANCE = 52;
    public static double SHOT_MAX_ANGLE_DEG = 30;
    // Shoot spots stay this far from the walls (robot center)
    public static double SHOT_WALL_MARGIN = 12;
    // At the shoot spot once this close and this slow, then it aims (the aim sets the last bit of heading)
    public static double SHOOT_ARRIVE_TOLERANCE = 1.5;
    public static double SHOOT_ARRIVE_SPEED = 6;
    // From this far out (path inches left) it aims and auto shoots like RT held while it finishes the drive. Before
    // that the flywheel already spins at the spot's RPM
    public static double SHOOT_AIM_DISTANCE = 12;

    // ---------------- Tuning: wall braking (hand driving only) ----------------
    public static boolean WALL_BRAKE = true;
    // Brakes so it would stop at a wall this far past the real one (so it ends touching the real one)
    public static double WALL_EXTRA = 0.2;
    // Loop and reading delay, seconds of travel added to the stopping distance
    public static double WALL_LATENCY = 0.05;
    // 2026-12-19: plans to stop at this deceleration (in/s^2), and brakes with reverse power to keep to it. Was the
    // Pedro coast curve with a little forward power left on, which stops much slower: 2026-12-14..18 Cayden logs
    // (forward / back) slowed ~150 in/s^2 at 0 power (15-40 in/s), ~215 at -0.4, only 20-50 at +0.2, so it hit
    // walls at 25-43 in/s. Raise it if it slows too early, lower it if it still hits
    public static double WALL_DECEL = 110;
    // Power cap = the plan's speed as power (+ WALL_KV_UP per in/s under it), fading to 0 within WALL_BRAKE_BAND in/s
    // of the plan; over the plan reverse power WALL_KV per in/s over, at most WALL_MAX_REVERSE. Offline sim with the
    // logged decelerations and 50 ms delay: reaches the wall at 5-8 in/s from 30-60 in/s (old: 16-21); WALL_KV_UP 0.03
    // sped back up near the wall (12-13 in/s)
    public static double WALL_BRAKE_BAND = 8;
    public static double WALL_KV = 0.03;
    public static double WALL_KV_UP = 0;
    public static double WALL_MAX_REVERSE = 0.5;
    // Pushing toward a wall slower than this (in/s) it never cuts the power under WALL_CREEP_POWER (forward power,
    // more when sideways, at most WALL_CREEP_MAX), so it always gets to the real wall even when the pose is off
    public static double WALL_CREEP_SPEED = 8;
    public static double WALL_CREEP_POWER = 0.15;
    public static double WALL_CREEP_MAX = 0.3;
    // Creep power fades to 0 over this many in/s up to WALL_CREEP_SPEED (a hard cutoff switched it on and off)
    public static double WALL_CREEP_FADE = 4;
    // Braking into a wall: along the wall it keeps the stick's own power, rounded up to full only when the stick's
    // part along the wall is over WALL_SLIDE_FULL_FROM (all the way by WALL_SLIDE_FULL_AT)
    public static double WALL_SLIDE_FULL_FROM = 0.8;
    public static double WALL_SLIDE_FULL_AT = 0.95;
    // Stick let go (or pulling back too little): still brakes for a wall it goes toward faster than this, in/s.
    // 2026-12-18 154545 t=74.8 s coasted into the wall at 36 in/s
    public static double WALL_COAST_BRAKE_SPEED = 5;
    // Touching a wall (power toward it, not moving) corrects the pose and learns where that wall is (WallContact).
    // Not with the flower down (it may be touching a flower, not the wall)
    public static boolean WALL_CONTACT_LEARN = true;

    // ---------------- Tuning: corner turn (hand driving, part of wall avoid) ----------------
    // Driving into a corner it turns by itself to face the end wall with the intake, side flat on the other wall.
    // g1 x turns it on / off (starts as CORNER_TURN), g1 y (wall avoid off) turns it off too
    public static boolean CORNER_TURN = true;
    // Starts when the stick's part toward a wall is over CORNER_STICK with the robot within CORNER_END_GAP of it
    // (robot edge, inches) and within CORNER_SIDE_GAP of the wall beside it. Ends when that part is under
    // CORNER_STICK_END, the robot leaves, or it faces the end wall within CORNER_TOLERANCE_DEG
    public static double CORNER_STICK = 0.3;
    public static double CORNER_STICK_END = 0.15;
    public static double CORNER_END_GAP = 18;
    public static double CORNER_SIDE_GAP = 6;
    public static double CORNER_TOLERANCE_DEG = 3;
    // Most turn power for it, and the push toward the side wall while turning if it was touching it (gap under
    // CORNER_HUG_GAP at the start). The turning push off keeps the corners from cutting in
    public static double CORNER_TURN_MAX_POWER = 0.6;
    public static double CORNER_HUG_POWER = 0.15;
    public static double CORNER_HUG_GAP = 1.5;
    // A push toward a wall that starts this close to it (inches) doesn't brake for that wall. A push = the stick's
    // part toward that wall over WALL_PRESS, after it was under it for WALL_REPRESS_SECONDS
    public static double WALL_IGNORE_DISTANCE = 2;
    public static double WALL_PRESS = 0.5;
    public static double WALL_REPRESS_SECONDS = 0.1;
    // Lowered flower intake (ramps) from the robot CAD: reaches this far in front of the center, this wide each side
    public static double FLOWER_DOWN_FRONT = 13.95;
    public static double FLOWER_DOWN_HALF_WIDTH = 8.4;
    // Counts as down this long after it is raised
    public static double FLOWER_RAISE_SECONDS = 0.4;
    // Field flowers' two metal posts at the bottom (field CAD "Flower Peanut Support", 0.4-3.9 in off the floor): one
    // box around both, this deep from the inner wall and this span along it. Only the lowered intake hits them
    public static double FLOWER_POST_DEPTH = 1.18;
    public static double FLOWER_POST_LOW_MIN = 46.80, FLOWER_POST_LOW_MAX = 50.35;
    public static double FLOWER_POST_HIGH_MIN = 93.65, FLOWER_POST_HIGH_MAX = 97.20;
    // Turning by hand: checks where the footprint goes this many seconds ahead at the turn power's rate (in steps of
    // WALL_TURN_STEP), WALL_TURN_COAST with the stick let go, and pushes off a wall just enough to stay within
    // WALL_EXTRA of it, with at most this power
    public static double WALL_TURN_HORIZON = 0.5;
    public static double WALL_TURN_COAST = 0.15;
    public static double WALL_TURN_STEP = 0.04;
    public static double WALL_TURN_MAX_PUSH = 0.8;
    // Acceleration it counts on to back off later (higher = hugs closer while turning, too high = corners hit), in/s^2
    public static double WALL_TURN_ACCEL = 20;
    // After a push off (only if it started within WALL_HUG_MAX_START_GAP in of the wall) it keeps driving back to the
    // gap it had: power per inch off, at most this power. Ends once back after the turn, when the stick pulls away from
    // the wall over WALL_HUG_RELEASE, or this many seconds after the last push
    public static double WALL_HUG_KP = 0.15;
    public static double WALL_HUG_MAX_POWER = 0.4;
    public static double WALL_HUG_MAX_START_GAP = 3;
    public static double WALL_HUG_RELEASE = 0.3;
    public static double WALL_HUG_TIMEOUT = 1.5;

    // ---------------- Tuning: g2 stick drives (Cayden teleop) ----------------
    // A click with the stick pushed past this picks a direction. The drive can't be taken over by g1 while the stick is
    // past G2_STICK_HOLD
    public static double G2_STICK_DIRECTION = 0.5;
    public static double G2_STICK_HOLD = 0.3;

    // ---------------- Tuning: auto park ----------------
    // Teleop length from start, and the robot must have stopped this long before its end, seconds
    public static double MATCH_SECONDS = 120;
    public static double PARK_STOP_EARLY = 0.6;
    // Park pick time: estimated drive time (estimateTime, or the turn at PARK_TURN_DPS if that is longer) x
    // PARK_TIME_SCALE + PARK_TIME_BASE for settling. Not field tested yet: raise them if it gets cut short
    public static double PARK_TIME_SCALE = 1.25;
    public static double PARK_TIME_BASE = 0.6;
    public static double PARK_TURN_DPS = 180;
    // Starts this much before the latest start that still fits, seconds
    public static double PARK_START_MARGIN = 0.4;
    // Estimate worked out every this many seconds from this match time on (it plans a path, ~ms)
    public static double PARK_ESTIMATE_EVERY = 0.25;
    public static double PARK_PLAN_FROM = 95;
    // Park poses, the same as the ThreeCycle LeftPark / RightPark autos
    public static final Pose BLUE_LEFT_PARK = new Pose(130.9674, 20.8556, Math.toRadians(180));
    public static final Pose BLUE_RIGHT_PARK = new Pose(130.9674, 50.5607, Math.toRadians(180));
    public static final Pose RED_LEFT_PARK = new Pose(13.0326, 121.3144, Math.toRadians(0));
    public static final Pose RED_RIGHT_PARK = new Pose(13.0326, 93.4393, Math.toRadians(0));

    private enum Mode { NONE, TO_FLOWER, FLOWER_IN, FLOWER_PRESS, FLOWER_SHAKE, FLOWER_HOLD, TO_SHOOT, SHOOT_HOLD,
        TO_MIRROR, TO_CORNER, CORNER_IN, CORNER_PUSH, TO_PARK, PARKED }
    private Mode mode = Mode.NONE;
    private String lastResult = "";
    // CornerParkTeleOp: corner to drive to once the field pose is known (null = none), and the one driven to
    private CornerParkBase.Corner pendingCorner = null, corner = null;
    private boolean cornerDone = false;

    private final Robot robot;
    private final Telemetry telemetry;
    private final boolean red;
    // Pickup poses on the -x, +x, -y and +y walls: this alliance's two auto flowers and the same two turned 180 deg
    private final Pose[] flowerPoses = new Pose[4];
    private final Pose volley1Pose;
    // Driver's forward and right on the field (from behind the park wall)
    private final double forwardX, rightY;

    // Path being driven
    private double[][] path;
    private int segment;
    private double pathLength;
    private double endHeading;
    private boolean faceTravel, backLeads;
    private double pathStart, pathTimeout;
    private double maxPower = DRIVE_MAX_POWER;
    // Must be able to stop with this much path left (NaN = only at the end), and done turning this much before the end
    private double holdAt = Double.NaN;
    private double turnDoneAt = DRIVE_TURN_DONE_BEFORE;
    // No end heading: holds this one once it gets there (NaN = not yet)
    private boolean freeEnd;
    private double heldHeading = Double.NaN;
    // Speed limit at each path point from how sharp it turns there, in/s
    private double[] pathCap;
    // Heading plan (planHeading, made on the path's first loop; null = none) and the heading counted on from the
    // path's start without wrapping, so the plan's long way turns are followed
    private double[] planS, planH;
    private boolean planPending;
    private double unwrappedHeading, lastHeading;
    // Aiming and shooting on the last part of a shoot drive
    private boolean shootAiming = false;
    private boolean aLast = false;
    // This loop's distance left on the path and whether it got there
    private double remaining;
    private Pose target;
    private double targetRPM = Double.NaN;
    // Flower: lowered at this time (NaN = not yet), shake center and step
    private double flowerLoweredAt = Double.NaN;
    private double flowerInStart;
    // Press on into the flower: started at, from where, slow (touching) since (NaN = not)
    private double pressStart, pressX, pressY, pressSlowSince = Double.NaN;
    private double shakeX, shakeY, shakeHeading, shakeStepStart;
    private int shakeStep;
    private double flowerTailUntil = Double.NEGATIVE_INFINITY;
    // Flower state from the last getState(), for the wall braking footprint
    private double flowerUpAt = Double.NEGATIVE_INFINITY;
    private boolean flowerDownNow = false;

    // Dpad per gamepad (0 = g1, 1 = g2): buttons held, since when, and the last one that drove in this press. Fired
    // starts full so a dpad held over from init (auto park choice) doesn't drive
    private final int[] dpadCombo = new int[2], dpadFired = {15, 15};
    private final double[] dpadSince = new double[2];

    // g2 drive: 0 = none, 1 = started by the right stick, 2 = the left stick, 3 = the dpad
    private int g2Drive = 0;
    private boolean g2RightClickLast = false, g2LeftClickLast = false;

    // Auto park: on (set at init), right spot instead of left, the op mode's seconds since start (NaN = not given)
    private boolean autoPark = false, parkRight = false, parkSkipped = false, g2BLast = false;
    private double matchSeconds = Double.NaN;
    private double parkEstimate = Double.NaN, parkEstimateAt = Double.NEGATIVE_INFINITY;
    private boolean parkWasBlocked = false;

    // Wall braking per wall (-x, +x, -y, +y)
    private final boolean[] wallPressing = new boolean[4];
    private final boolean[] wallIgnore = new boolean[4];
    private final double[] wallReleasedAt = {Double.NEGATIVE_INFINITY, Double.NEGATIVE_INFINITY,
            Double.NEGATIVE_INFINITY, Double.NEGATIVE_INFINITY};
    private final double[] wallGap = new double[4];
    private final boolean[] wallIgnoreNow = new boolean[4];
    private boolean wallBraking = false, wallTurnPush = false;
    // g1 y toggles wall braking, g1 x the corner turn. Last states start true so a press held over from init doesn't
    // count
    private boolean wallAvoid = WALL_BRAKE, yLast = true;
    private boolean cornerTurnOn = CORNER_TURN, xLast = true;
    // Corner turn: turning now, end wall (intake faces it), side wall (stays touching it if hug), done until reset
    private boolean cornerActive = false, cornerHug = false, cornerTurnDone = false;
    private int cornerEnd = -1, cornerSide = -1;
    private final double[] cornerGap = new double[4];
    // Wall contacts (corrects the pose, learns the walls)
    private final WallContact wallContact = new WallContact();
    private String lastContact = "";
    private final double[] futureGap = new double[4];
    private final double[] turnSpeed = new double[4];
    private final double[] wallCap = new double[4];
    private final double[] hugPower = new double[4];
    private final boolean[] hugActive = new boolean[4];
    private final double[] hugGap = new double[4];
    private final double[] hugLastPush = new double[4];

    // g2 left stick past this far left / right / down picks the park spot / holds the park, and the other axis under
    // PARK_STICK_OFF_AXIS (so diagonals for the shoot spot drives don't count)
    public static double PARK_STICK = 0.7;
    public static double PARK_STICK_OFF_AXIS = 0.5;
    private boolean parkStickPushed = false, parkStickClicked = false, parkStickRight = false;
    private double parkStickClickAt = Double.NEGATIVE_INFINITY;
    private final AutoPreload autoPreload;

    // Shoots with the RPM sweep fit (SweepShotConfig, 2026-12-14). False = the older settings like the other teleops.
    // Only changed here in code
    public static final boolean USE_SWEEP_SHOT_CONFIG = true;

    // False = ParkButtonMap: the plain WorkingBotButtonMap teleop plus auto park only. Called from the constructor,
    // return a constant
    protected boolean caydenControls() {
        return true;
    }

    @Override
    protected boolean useSweepShotConfig() {
        return caydenControls() ? USE_SWEEP_SHOT_CONFIG : super.useSweepShotConfig();
    }

    @Override
    protected boolean g2StickDrivesEnabled() {
        return caydenControls();
    }

    // Slow final aim to a tighter tolerance (WorkingBotButtonMap.FINE_AIM_*) and no pauses in the rest of a volley
    // (AutoShootCheck.VOLLEY_NEEDED_GAP), 2026-12-14
    public static final boolean USE_FINE_AIM = true;
    public static final boolean USE_VOLLEY_FEED = true;

    @Override
    protected boolean useFineAim() {
        return caydenControls() ? USE_FINE_AIM : super.useFineAim();
    }

    @Override
    protected boolean useVolleyFeed() {
        return caydenControls() ? USE_VOLLEY_FEED : super.useVolleyFeed();
    }

    public CaydenButtonMap(OpMode op, Robot r, boolean red) {
        super(op, r, red);
        robot = r;
        telemetry = op.telemetry;
        this.red = red;
        autoPreload = new AutoPreload(r);
        Pose a = red ? ThreeCycleRedBase.FLOWER_POSE : ThreeCycleBlueBase.FLOWER_POSE;
        Pose b = red ? ThreeCycleRedBase.EXTRA_INTAKE_END_POSE : ThreeCycleBlueBase.EXTRA_INTAKE_END_POSE;
        for (Pose p : new Pose[]{a, b, turn180(a), turn180(b)}) {
            flowerPoses[wallOf(p.heading())] = p;
        }
        volley1Pose = red ? ThreeCycleRedBase.SHOOT_POSE_1_0 : ThreeCycleBlueBase.SHOOT_POSE_1_0;
        // Blue parks on x = 144 and drives forward toward -x, red the other way
        forwardX = red ? 1 : -1;
        rightY = red ? -1 : 1;
    }

    private static Pose turn180(Pose p) {
        return new Pose(144 - p.x(), 144 - p.y(), p.heading() + Math.PI);
    }

    // Wall the intake faces at this heading: 0 = -x, 1 = +x, 2 = -y, 3 = +y
    private static int wallOf(double heading) {
        double c = Math.cos(heading), s = Math.sin(heading);
        if (Math.abs(c) > Math.abs(s)) {
            return c > 0 ? 1 : 0;
        }
        return s > 0 ? 3 : 2;
    }

    // g1 left bumper is the intake here, not the flower turn
    @Override
    protected boolean flowerTurnEnabled() {
        return !caydenControls();
    }

    // g1 x is the corner turn toggle here, not the right bumper's intake only toggle
    @Override
    protected boolean travelToggleEnabled() {
        return !caydenControls();
    }

    // ---------------- Dpad drives ----------------

    @Override
    protected boolean updateAutoDrive(KalmanPositionFilter.FieldPosition position, boolean fieldPoseKnown,
                                      double[] out) {
        double now = System.nanoTime() / 1e9;
        boolean cayden = caydenControls();
        boolean a = cayden && g1.a;
        boolean aPressed = a && !aLast;
        aLast = a;
        boolean yHeld = cayden && g1.y;
        if (yHeld && !yLast) {
            wallAvoid = !wallAvoid;
        }
        yLast = yHeld;
        boolean xHeld = cayden && g1.x;
        if (xHeld && !xLast) {
            cornerTurnOn = !cornerTurnOn;
        }
        xLast = xHeld;
        // g2 b: switches the park spot, and holds the park while pressed
        boolean bHeld = isG2BHeld();
        if (bHeld && !g2BLast) {
            parkRight = !parkRight;
            parkEstimateAt = Double.NEGATIVE_INFINITY;
        }
        g2BLast = bHeld;
        boolean parkStickDown = cayden && readParkStick(now);
        if (mode == Mode.NONE) {
            g2Drive = 0;
        }
        // A g2 stick drive can't be taken over by g1 while its stick is off center, nor can a park
        boolean g2Held = g2Drive != 0 && g2StickOff(g2Drive);
        boolean parking = mode == Mode.TO_PARK || mode == Mode.PARKED;
        boolean locked = g2Held || parking;
        if (driverInput() && !locked) {
            // The driver takes over. At a flower the intake keeps going a moment and the flower stays down
            if (isFlowerMode()) {
                flowerTailUntil = now + FLOWER_TAIL_SECONDS;
            }
            if (mode != Mode.NONE) {
                lastResult = "taken over by the driver";
            }
            mode = Mode.NONE;
            readDpad(0, g1.dpad_up, g1.dpad_down, g1.dpad_left, g1.dpad_right, now, false, position);
        } else {
            readDpad(0, g1.dpad_up, g1.dpad_down, g1.dpad_left, g1.dpad_right, now,
                    cayden && fieldPoseKnown && !locked, position);
            if (aPressed && fieldPoseKnown && !locked) {
                startMirror(position.xInches, position.yInches, position.headingRadians, now);
            }
        }
        if (cayden) {
            // g2 dpad = g1's dpad drives, starts even while g1 drives
            readDpad(1, g2.dpad_up, g2.dpad_down, g2.dpad_left, g2.dpad_right, now,
                    fieldPoseKnown && mode != Mode.PARKED, position);
            readG2Sticks(now, fieldPoseKnown, position);
        }
        if (pendingCorner != null && fieldPoseKnown && !driverInput()) {
            startCorner(position.xInches, position.yInches, position.headingRadians, pendingCorner, now);
            pendingCorner = null;
        }
        g2Held = g2Drive != 0 && mode != Mode.NONE && g2StickOff(g2Drive);
        updatePark(now, position, fieldPoseKnown, bHeld || parkStickDown, g2Held);
        if (!fieldPoseKnown && mode != Mode.NONE) {
            mode = Mode.NONE;
            lastResult = "no field position";
        }
        showTelemetry(g2Held);
        if (mode == Mode.NONE || mode == Mode.SHOOT_HOLD) {
            // SHOOT_HOLD aims through isAimHeld()
            return false;
        }
        out[0] = out[1] = out[2] = 0;
        double x = position.xInches, y = position.yInches, h = position.headingRadians;
        double speed = Math.hypot(getVelX(), getVelY());
        switch (mode) {
            case TO_FLOWER: {
                // Path left to the spot in front of the flower
                double toSpot = remaining - FLOWER_APPROACH_DISTANCE;
                double headingOff = Math.abs(Math.IEEEremainder(endHeading - h, 2 * Math.PI));
                // Lower just before the spot, once it faces the flower
                if (Double.isNaN(flowerLoweredAt) && toSpot <= Math.max(1, speed * FLOWER_LOWER_TIME)
                        && headingOff <= Math.toRadians(FLOWER_LOWER_MAX_HEADING_DEG)) {
                    flowerLoweredAt = now;
                }
                // Not down by the time it gets to the spot: slows to stop there
                boolean ready = !Double.isNaN(flowerLoweredAt)
                        && now - flowerLoweredAt + Math.max(0, toSpot) / Math.max(5, speed) >= FLOWER_LOWER_TIME;
                holdAt = ready ? Double.NaN : FLOWER_APPROACH_DISTANCE;
                boolean there = followPath(x, y, h, out);
                if (there) {
                    startShake(x, y, now);
                } else if (ready && remaining <= FLOWER_APPROACH_DISTANCE + 0.5) {
                    // Past the spot: intake on, on into the flower on the same path
                    flowerInStart = now;
                    mode = Mode.FLOWER_IN;
                } else if (timedOut(now)) {
                    stop("timed out on the way to the flower");
                }
                break;
            }
            case FLOWER_IN: {
                boolean there = followPath(x, y, h, out);
                double t = now - flowerInStart;
                boolean stalled = t > STALL_MIN_TIME && Math.hypot(target.x() - x, target.y() - y) < STALL_DISTANCE
                        && speed < STALL_SPEED;
                if (stalled) {
                    // Already pushed against it
                    startShake(x, y, now);
                } else if (there || t > FLOWER_IN_TIMEOUT) {
                    pressStart = now;
                    pressX = x;
                    pressY = y;
                    pressSlowSince = Double.NaN;
                    mode = Mode.FLOWER_PRESS;
                }
                break;
            }
            case FLOWER_PRESS: {
                double c = Math.cos(target.heading()), s = Math.sin(target.heading());
                double t = now - pressStart;
                double forwardSpeed = getVelX() * c + getVelY() * s;
                if (t > FLOWER_CONTACT_TIME && forwardSpeed < FLOWER_CONTACT_SPEED) {
                    if (Double.isNaN(pressSlowSince)) pressSlowSince = now;
                } else {
                    pressSlowSince = Double.NaN;
                }
                boolean contact = !Double.isNaN(pressSlowSince) && now - pressSlowSince >= FLOWER_CONTACT_TIME;
                double traveled = (x - pressX) * c + (y - pressY) * s;
                if (contact || t > FLOWER_PRESS_TIMEOUT || traveled > FLOWER_PRESS_MAX_TRAVEL) {
                    double past = (x - target.x()) * c + (y - target.y()) * s;
                    android.util.Log.i("CaydenFlower", String.format(java.util.Locale.US,
                            "press %s after %.2f s, %.1f in past the pickup pose", contact ? "touched"
                                    : traveled > FLOWER_PRESS_MAX_TRAVEL ? "went too far" : "timed out", t, past));
                    startShake(x, y, now);
                    break;
                }
                // Forward, kept on the flower's line and heading
                double left = -(x - target.x()) * s + (y - target.y()) * c;
                double side = Math.max(-0.2, Math.min(0.2, -left * SHAKE_KP));
                out[0] = c * FLOWER_PRESS_POWER - s * side;
                out[1] = s * FLOWER_PRESS_POWER + c * side;
                out[2] = getAimRotationPower(Math.IEEEremainder(target.heading() - h, 2 * Math.PI), 0,
                        Math.toRadians(DRIVE_TURN_TOLERANCE_DEG));
                break;
            }
            case FLOWER_SHAKE:
                if (shake(x, y, h, now, out)) {
                    mode = Mode.FLOWER_HOLD;
                    lastResult = "at the flower, intaking (move to take over)";
                }
                break;
            case FLOWER_HOLD:
                // Pushes lightly into the flower with the intake on until the driver moves
                out[0] = Math.cos(shakeHeading) * FLOWER_HOLD_POWER;
                out[1] = Math.sin(shakeHeading) * FLOWER_HOLD_POWER;
                break;
            case TO_SHOOT: {
                boolean there = followPath(x, y, h, out);
                if (!shootAiming && remaining <= SHOOT_AIM_DISTANCE) {
                    // Aims and auto shoots (isAimHeld) while it finishes the drive. A fresh BALLS_PER_PRESS count
                    shootAiming = true;
                    startNewShootPress();
                }
                // Keeps the path's turn to the spot's aimed heading until there (the aim's full power turn cut the
                // drive power, 2026-12-14). Auto shoot already feeds once the moving shot lines up
                boolean close = Math.hypot(target.x() - x, target.y() - y) < SHOOT_ARRIVE_TOLERANCE
                        && speed < SHOOT_ARRIVE_SPEED;
                if (there || close || timedOut(now)) {
                    mode = Mode.SHOOT_HOLD;
                    if (!shootAiming) {
                        startNewShootPress();
                    }
                    shootAiming = false;
                    lastResult = timedOut(now) ? "shoot spot timed out, shooting from here" : "shooting (move to take over)";
                    // Aims from the next loop
                    out[0] = out[1] = 0;
                    out[2] = Double.NaN;
                }
                break;
            }
            case TO_CORNER:
                if (followPath(x, y, h, out)) {
                    // Straight in from the stage spot, heading kept
                    startPath(x, y, h, new double[][]{{x, y}, {target.x(), target.y()}}, target.heading(), now);
                    faceTravel = false;
                    mode = Mode.CORNER_IN;
                } else if (timedOut(now)) {
                    stop("corner drive timed out");
                }
                break;
            case CORNER_IN: {
                boolean there = followPath(x, y, h, out);
                double t = now - pathStart;
                boolean stalled = t > STALL_MIN_TIME && Math.hypot(target.x() - x, target.y() - y) < STALL_DISTANCE
                        && speed < STALL_SPEED;
                if (there || stalled || timedOut(now)) {
                    // Holds a spot past both walls so it ends pressed flat into the corner
                    Pose push = new Pose(target.x() + corner.towardX() * CornerParkBase.PUSH_IN,
                            target.y() + corner.towardY() * CornerParkBase.PUSH_IN, target.heading());
                    startPath(x, y, h, new double[][]{{x, y}, {push.x(), push.y()}}, push.heading(), now);
                    faceTravel = false;
                    mode = Mode.CORNER_PUSH;
                }
                break;
            }
            case CORNER_PUSH:
                followPath(x, y, h, out);
                if (now - pathStart > CornerParkBase.PUSH_TIME) {
                    mode = Mode.NONE;
                    cornerDone = true;
                    lastResult = "in the " + corner.label + " corner";
                }
                break;
            case TO_MIRROR:
                if (followPath(x, y, h, out)) {
                    mode = Mode.NONE;
                    lastResult = "mirrored";
                } else if (timedOut(now)) {
                    stop("mirror drive timed out");
                }
                break;
            case TO_PARK: {
                boolean there = followPath(x, y, h, out);
                if (there || matchSeconds >= MATCH_SECONDS - PARK_STOP_EARLY) {
                    // Stops here, the drive motors brake
                    mode = Mode.PARKED;
                    out[0] = out[1] = out[2] = 0;
                    lastResult = there ? "parked" : String.format(java.util.Locale.US,
                            "out of time, stopped %.1f in from the park spot", Math.hypot(target.x() - x, target.y() - y));
                }
                break;
            }
            case PARKED:
                // Sits still to the end
                break;
            default:
                break;
        }
        return true;
    }

    // Any g1 stick, trigger or bumper
    private boolean driverInput() {
        return Math.hypot(g1.left_stick_x, g1.left_stick_y) > LEFT_STICK_TRIGGER
                || Math.abs(g1.right_stick_x) > RIGHT_STICK_TRIGGER
                || g1.right_trigger > 0.3 || g1.left_trigger > 0.3
                || g1.right_bumper;
    }

    // The g2 stick that started a drive (1 right, 2 left) is off center, or (3) the g2 dpad is held
    private boolean g2StickOff(int stick) {
        if (stick == 3) {
            return g2.dpad_up || g2.dpad_down || g2.dpad_left || g2.dpad_right;
        }
        return stick == 1 ? Math.hypot(g2.right_stick_x, g2.right_stick_y) > G2_STICK_HOLD
                : Math.hypot(g2.left_stick_x, g2.left_stick_y) > G2_STICK_HOLD;
    }

    // g2 right stick click = the flower the stick points at (nearest with it centered), left stick click on a diagonal =
    // that dpad diagonal's shoot spot. Replaces any drive but a park while g2 b is held
    private void readG2Sticks(double now, boolean fieldPoseKnown, KalmanPositionFilter.FieldPosition position) {
        boolean right = g2.right_stick_button, left = g2.left_stick_button;
        boolean rightPressed = right && !g2RightClickLast, leftPressed = left && !g2LeftClickLast;
        g2RightClickLast = right;
        g2LeftClickLast = left;
        // Parked: stays still to the end
        if (!fieldPoseKnown || mode == Mode.PARKED || (!rightPressed && !leftPressed)) {
            return;
        }
        double x = position.xInches, y = position.yInches, h = position.headingRadians;
        if (rightPressed) {
            double sx = g2.right_stick_x, sy = g2.right_stick_y;
            if (Math.hypot(sx, sy) >= G2_STICK_DIRECTION) {
                // Stick up is negative
                boolean vertical = Math.abs(sy) >= Math.abs(sx);
                startDpadDrive(vertical && sy < 0, vertical && sy > 0, !vertical && sx < 0, !vertical && sx > 0,
                        x, y, h, now);
            } else {
                Pose flower = flowerPoses[wallOf(getNearestFlowerHeading(x - 72, y - 72))];
                startFlower(x, y, h, flower, now);
            }
            g2Drive = 1;
        } else {
            double sx = g2.left_stick_x, sy = g2.left_stick_y;
            if (Math.hypot(sx, sy) < G2_STICK_DIRECTION) {
                lastResult = "g2 left stick click: push the stick toward a diagonal";
                return;
            }
            startDpadDrive(sy < 0, sy >= 0, sx < 0, sx >= 0, x, y, h, now);
            g2Drive = 2;
        }
    }

    // g2 left stick: left / right picks the park spot when it comes back to center (not if clicked on the way, that's a
    // shoot spot drive). Returns true while it's held down (no auto park)
    private boolean readParkStick(double now) {
        double sx = g2.left_stick_x, sy = g2.left_stick_y;
        if (g2.left_stick_button) {
            parkStickClickAt = now;
            parkStickClicked = true;
        }
        if (!parkStickPushed) {
            if (Math.abs(sx) > PARK_STICK && Math.abs(sy) < PARK_STICK_OFF_AXIS) {
                parkStickPushed = true;
                parkStickRight = sx > 0;
                parkStickClicked = g2.left_stick_button || now - parkStickClickAt < STICK_CLICK_GRACE;
            }
        } else if (Math.hypot(sx, sy) < STICK_REARM) {
            parkStickPushed = false;
            if (!parkStickClicked && parkRight != parkStickRight) {
                parkRight = parkStickRight;
                parkEstimateAt = Double.NEGATIVE_INFINITY;
                if (mode == Mode.TO_PARK) {
                    // Plans again to the new spot
                    mode = Mode.NONE;
                    lastResult = "park spot switched";
                }
            }
        }
        // Stick up is negative
        return sy > PARK_STICK && Math.abs(sx) < PARK_STICK_OFF_AXIS;
    }

    @Override
    protected boolean rightStickSidePush(boolean right) {
        if (!caydenControls()) {
            return false;
        }
        autoPreload.setOn(!right, System.nanoTime() / 1e9);
        // One long buzz = off, two short = on
        if (right) {
            g2.rumble(400);
        } else {
            g2.rumbleBlips(2);
        }
        return true;
    }

    // Auto park on or off, set by the op mode at init
    public void setAutoPark(boolean on) {
        autoPark = on;
    }

    public boolean isAutoParkOn() {
        return autoPark;
    }

    public boolean isParkRight() {
        return parkRight;
    }

    // Seconds since the op mode's start, every loop
    public void setMatchSeconds(double seconds) {
        matchSeconds = seconds;
    }

    private Pose parkPose() {
        if (red) {
            return parkRight ? RED_RIGHT_PARK : RED_LEFT_PARK;
        }
        return parkRight ? BLUE_RIGHT_PARK : BLUE_LEFT_PARK;
    }

    // Starts the park once it is due. Never while g2 b is held (that also stops one on the way) or g2 holds a stick
    // drive, and not at all once it no longer fits before MATCH_SECONDS - PARK_STOP_EARLY
    private void updatePark(double now, KalmanPositionFilter.FieldPosition position, boolean fieldPoseKnown,
                            boolean bHeld, boolean g2Held) {
        if (!autoPark || Double.isNaN(matchSeconds) || parkSkipped) {
            return;
        }
        boolean parking = mode == Mode.TO_PARK || mode == Mode.PARKED;
        if (bHeld || g2Held) {
            if (mode == Mode.TO_PARK && bHeld) {
                mode = Mode.NONE;
                lastResult = "park held by g2 b";
            }
            parkWasBlocked = true;
            return;
        }
        if (parking || !fieldPoseKnown || matchSeconds < PARK_PLAN_FROM) {
            return;
        }
        double x = position.xInches, y = position.yInches, h = position.headingRadians;
        if (parkWasBlocked || now - parkEstimateAt >= PARK_ESTIMATE_EVERY) {
            parkEstimate = parkTimeEstimate(x, y, h);
            parkEstimateAt = now;
            parkWasBlocked = false;
        }
        double latestStart = MATCH_SECONDS - PARK_STOP_EARLY - parkEstimate;
        if (matchSeconds < latestStart - PARK_START_MARGIN) {
            return;
        }
        if (matchSeconds > latestStart) {
            parkSkipped = true;
            lastResult = "no time left to park, not parking";
            return;
        }
        Pose p = parkPose();
        target = p;
        startPath(x, y, h, planPath(x, y, p.x(), p.y()), p.heading(), now);
        g2Drive = 0;
        mode = Mode.TO_PARK;
        lastResult = "parking";
    }

    // Seconds to the park spot from here
    private double parkTimeEstimate(double x, double y, double h) {
        Pose p = parkPose();
        double[][] pts = planPath(x, y, p.x(), p.y());
        double drive = pts.length > 1 ? estimateTime(pts[0], java.util.Arrays.copyOfRange(pts, 1, pts.length)) : 0;
        double turn = turnSize(h, p.heading()) / Math.toRadians(Math.max(1, PARK_TURN_DPS));
        return Math.max(drive, turn) * PARK_TIME_SCALE + PARK_TIME_BASE;
    }

    private boolean isFlowerMode() {
        return mode == Mode.FLOWER_IN || mode == Mode.FLOWER_PRESS || mode == Mode.FLOWER_SHAKE
                || mode == Mode.FLOWER_HOLD;
    }

    private void startShake(double x, double y, double now) {
        shakeX = x;
        shakeY = y;
        shakeHeading = target.heading();
        shakeStep = 0;
        shakeStepStart = now;
        mode = Mode.FLOWER_SHAKE;
    }

    private boolean timedOut(double now) {
        return now - pathStart > pathTimeout;
    }

    private void stop(String why) {
        mode = Mode.NONE;
        lastResult = why;
    }

    // Starts a drive once a dpad combination has been held DPAD_SETTLE_SECONDS. Letting go of part of a diagonal
    // doesn't start the single button's drive
    // pad 0 = g1, 1 = g2 (a g2 drive can't be taken over by g1 while the dpad is held)
    private void readDpad(int pad, boolean upB, boolean downB, boolean leftB, boolean rightBtn, double now,
                          boolean canStart, KalmanPositionFilter.FieldPosition position) {
        int combo = (upB ? 1 : 0) | (downB ? 2 : 0) | (leftB ? 4 : 0) | (rightBtn ? 8 : 0);
        if ((combo & 3) == 3 || (combo & 12) == 12) {
            // Opposite buttons together mean nothing
            combo = 0;
        }
        if (combo == 0) {
            dpadCombo[pad] = 0;
            dpadFired[pad] = 0;
            return;
        }
        if (combo != dpadCombo[pad]) {
            dpadCombo[pad] = combo;
            dpadSince[pad] = now;
        }
        if (!canStart) {
            // Held while the driver drives (or with no field position): this press does nothing
            dpadFired[pad] |= combo;
            return;
        }
        if (now - dpadSince[pad] < DPAD_SETTLE_SECONDS || (dpadFired[pad] & combo) == combo) {
            return;
        }
        dpadFired[pad] = combo;
        boolean up = (combo & 1) != 0, down = (combo & 2) != 0, left = (combo & 4) != 0, rightB = (combo & 8) != 0;
        startDpadDrive(up, down, left, rightB, position.xInches, position.yInches, position.headingRadians, now);
        g2Drive = pad == 1 ? 3 : 0;
    }

    // The g1 dpad's drive for these buttons: a diagonal = a shoot spot, one button = the flower on that wall
    private void startDpadDrive(boolean up, boolean down, boolean left, boolean rightB, double x, double y, double h,
                                double now) {
        if ((up || down) && (left || rightB)) {
            // Field side the driver calls left or right: +1 = +y, -1 = -y
            double side = rightB ? rightY : -rightY;
            Pose spot = up ? volley1Spot(side) : closestShootSpot(x, y, side);
            startShoot(x, y, h, spot, now);
        } else {
            // Wall the dpad points at, in the driver's view
            double dx = 0, dy = 0;
            if (up) dx = forwardX;
            if (down) dx = -forwardX;
            if (rightB) dy = rightY;
            if (left) dy = -rightY;
            int wall = dx < 0 ? 0 : dx > 0 ? 1 : dy < 0 ? 2 : 3;
            startFlower(x, y, h, flowerPoses[wall], now);
        }
    }

    // To the lead-in spot behind the flower, then straight in through the spot in front of it to the flower
    private void startFlower(double x, double y, double h, Pose flower, double now) {
        target = flower;
        Pose leadIn = behind(flower, FLOWER_APPROACH_DISTANCE + FLOWER_LEAD_IN);
        double[][] toLeadIn = planPath(x, y, leadIn.x(), leadIn.y());
        double[][] points = java.util.Arrays.copyOf(toLeadIn, toLeadIn.length + 1);
        points[toLeadIn.length] = new double[]{flower.x(), flower.y()};
        startPath(x, y, h, points, flower.heading(), now);
        // Lined up by the spot in front of the flower
        turnDoneAt = FLOWER_APPROACH_DISTANCE + DRIVE_TURN_DONE_BEFORE;
        pathTimeout += FLOWER_IN_TIMEOUT;
        flowerLoweredAt = Double.NaN;
        mode = Mode.TO_FLOWER;
        lastResult = String.format(java.util.Locale.US, "to the flower at (%.0f, %.0f)", flower.x(), flower.y());
    }

    private void startShoot(double x, double y, double h, Pose spot, double now) {
        target = spot;
        startPath(x, y, h, planPath(x, y, spot.x(), spot.y()), spot.heading(), now);
        shootAiming = false;
        mode = Mode.TO_SHOOT;
        lastResult = String.format(java.util.Locale.US, "to shoot from (%.0f, %.0f)", spot.x(), spot.y());
    }

    // Same spot across the HIVE's tipping axis (y = 72), under or around the HIVE. Heading free unless near a wall
    private void startMirror(double x, double y, double h, double now) {
        g2Drive = 0;
        double[] s = inBlocked(x, y) ? pushOut(x, y) : new double[]{x, y};
        double tx = s[0], ty = 144 - s[1];
        if (Math.hypot(tx - x, ty - y) < MIRROR_MIN_DISTANCE) {
            stop("mirror: already on the middle line");
            return;
        }
        double lo = SimpleParkBase.WALL_INSET + MIRROR_FREE_HEADING_MARGIN, hi = 144 - lo;
        boolean free = tx > lo && tx < hi && ty > lo && ty < hi;
        target = new Pose(tx, ty, free ? h : -h);
        startPath(x, y, h, planPath(x, y, tx, ty), free ? Double.NaN : -h, now);
        mode = Mode.TO_MIRROR;
        lastResult = String.format(java.util.Locale.US, "mirror to (%.0f, %.0f)", tx, ty);
    }

    // CornerParkTeleOp: drives to this corner on the first loop with a field pose, like the CornerPark autos
    public void driveToCornerAtStart(CornerParkBase.Corner c) {
        pendingCorner = c;
    }

    // True once pushed into the corner
    public boolean isCornerDone() {
        return cornerDone;
    }

    // Around the HIVE to the spot STAGE_OFF off both walls, then straight in and pushed into the corner
    private void startCorner(double x, double y, double h, CornerParkBase.Corner c, double now) {
        corner = c;
        target = c.pose();
        double sx = target.x() - c.towardX() * CornerParkBase.STAGE_OFF;
        double sy = target.y() - c.towardY() * CornerParkBase.STAGE_OFF;
        startPath(x, y, h, planPath(x, y, sx, sy), target.heading(), now);
        mode = Mode.TO_CORNER;
        cornerDone = false;
        // A dpad still held from the corner choice at init doesn't start a flower drive
        dpadFired[0] = dpadFired[1] = 15;
        lastResult = "to the " + c.label + " corner";
    }

    // Auto volley 1 pose, or the same across y = 72 for the other side
    private Pose volley1Spot(double side) {
        double y = Math.signum(volley1Pose.y() - 72) == side ? volley1Pose.y() : 144 - volley1Pose.y();
        return aimedSpot(volley1Pose.x(), y);
    }

    // Closest spot to (x, y) that is SHOT_MIN_DISTANCE to SHOT_MAX_DISTANCE from the CELL on that side and at most
    // SHOT_MAX_ANGLE_DEG off straight out from it
    private Pose closestShootSpot(double x, double y, double side) {
        double cellX = 72 + (red ? -ShotCalculator.HIVE_X_FROM_CENTER : ShotCalculator.HIVE_X_FROM_CENTER);
        double cellY = 72 + side * ShotCalculator.CELL_Y_FROM_CENTER;
        double along = x - cellX, out = (y - cellY) * side;
        double angle = Math.atan2(along, out);
        double maxAngle = Math.toRadians(SHOT_MAX_ANGLE_DEG);
        double clamped = Math.max(-maxAngle, Math.min(maxAngle, angle));
        // Inside the angle: same distance. Outside: the closest point on the edge line
        double dist = Math.hypot(along, out) * Math.cos(angle - clamped);
        dist = Math.max(SHOT_MIN_DISTANCE, Math.min(SHOT_MAX_DISTANCE, dist));
        double sx = cellX + dist * Math.sin(clamped);
        double sy = cellY + side * dist * Math.cos(clamped);
        double lo = SimpleParkBase.WALL_INSET + SHOT_WALL_MARGIN, hi = 144 - lo;
        return aimedSpot(Math.max(lo, Math.min(hi, sx)), Math.max(lo, Math.min(hi, sy)));
    }

    // Pose at (x, y) facing the shot standing still there, and that shot's RPM for the drive there
    private Pose aimedSpot(double x, double y) {
        double cellX = 72 + (red ? -ShotCalculator.HIVE_X_FROM_CENTER : ShotCalculator.HIVE_X_FROM_CENTER);
        double cellY = 72 + (y >= 72 ? 1 : -1) * ShotCalculator.CELL_Y_FROM_CENTER;
        double heading = Math.atan2(cellY - y, cellX - x) + ShotCalculator.PEDRO_HEADING_OFFSET;
        targetRPM = Double.NaN;
        for (int i = 0; i < 2; i++) {
            ShotCalculator.Shot s = ShotCalculator.solve(x, y, heading, 0, 0, 0, 0, 0, red, false);
            if (s == null || !s.valid) {
                break;
            }
            heading = s.heading;
            targetRPM = s.rpm;
        }
        return new Pose(x, y, heading);
    }

    private static Pose behind(Pose p, double distance) {
        return new Pose(p.x() - Math.cos(p.heading()) * distance, p.y() - Math.sin(p.heading()) * distance,
                p.heading());
    }

    // ---------------- Paths ----------------

    // Fastest way from start to end past the HIVE (straight if it is clear, under it through the passage, or round
    // its corners), as points. The robot center keeps HIVE_CLEARANCE from the HIVE box outside the passage
    private double[][] planPath(double sx, double sy, double ex, double ey) {
        double[] first = {sx, sy};
        double[][] hull = hiveRing(HIVE_CLEARANCE);
        // An end too close: to straight out from it, then in
        boolean endOut = inBlocked(ex, ey);
        double[] end = endOut ? pushOut(ex, ey) : new double[]{ex, ey};
        // A start in a kept clear part: straight out of it first, out from the HIVE, or if it is under the HIVE's end
        // also sideways into the passage
        java.util.List<double[]> outs = new java.util.ArrayList<>();
        if (inBlocked(sx, sy)) {
            outs.add(pushOut(sx, sy));
            boolean under = sx >= HIVE_MIN_X && sx <= HIVE_MAX_X && sy >= HIVE_MIN_Y && sy <= HIVE_MAX_Y;
            if (UNDER_HIVE && under) {
                double lx = sx < UNDER_HIVE_MIN_X ? UNDER_HIVE_MIN_X + 0.5 : UNDER_HIVE_MAX_X - 0.5;
                outs.add(new double[]{lx, sy});
            }
        } else {
            outs.add(first);
        }
        double[][] best = null;
        double bestTime = Double.POSITIVE_INFINITY;
        for (double[] s : outs) {
            double[][] route = routeFrom(s, end, hull);
            java.util.List<double[]> pts = new java.util.ArrayList<>();
            if (s != first) pts.add(s);
            java.util.Collections.addAll(pts, route);
            double[][] cand = pts.toArray(new double[0][]);
            double t = estimateTime(first, cand);
            if (t < bestTime) {
                bestTime = t;
                best = cand;
            }
        }
        java.util.List<double[]> path = new java.util.ArrayList<>();
        path.add(first);
        java.util.Collections.addAll(path, best);
        if (endOut) path.add(new double[]{ex, ey});
        return path.toArray(new double[0][]);
    }

    // Points after s to end: end alone if the straight line is clear, otherwise the fastest way through the passage
    // nodes and the corner points (round corners out at each HIVE_ROUTE_EXTRA, and sharp square corners)
    private double[][] routeFrom(double[] s, double[] end, double[][] hull) {
        if (!blocked(s[0], s[1], end[0], end[1], hull)) {
            return new double[][]{end};
        }
        double[][] bestRoute = null;
        double bestTime = Double.POSITIVE_INFINITY;
        double half = Math.PI / 4 / cornerSteps();
        double lo = SimpleParkBase.WALL_INSET + ROUTE_WALL_MARGIN, hi = 144 - lo;
        // Passage ends, just outside the kept clear ring below and above the HIVE
        double out = HIVE_CLEARANCE / Math.cos(half) + 0.3;
        double mid = (UNDER_HIVE_MIN_X + UNDER_HIVE_MAX_X) / 2;
        double[][] passage = !UNDER_HIVE ? new double[0][] : new double[][]{
                {UNDER_HIVE_MIN_X, HIVE_MIN_Y - out}, {mid, HIVE_MIN_Y - out}, {UNDER_HIVE_MAX_X, HIVE_MIN_Y - out},
                {UNDER_HIVE_MIN_X, HIVE_MAX_Y + out}, {mid, HIVE_MAX_Y + out}, {UNDER_HIVE_MAX_X, HIVE_MAX_Y + out}};
        for (int k = 0; k <= HIVE_ROUTE_EXTRA.length; k++) {
            double[][] ring;
            if (k < HIVE_ROUTE_EXTRA.length) {
                // Chords between these points stay clear of the hull
                ring = hiveRing(out + HIVE_ROUTE_EXTRA[k]);
            } else {
                double m = HIVE_CLEARANCE + 0.3;
                ring = new double[][]{{HIVE_MAX_X + m, HIVE_MIN_Y - m}, {HIVE_MAX_X + m, HIVE_MAX_Y + m},
                        {HIVE_MIN_X - m, HIVE_MAX_Y + m}, {HIVE_MIN_X - m, HIVE_MIN_Y - m}};
            }
            double[][] nodes = new double[ring.length + passage.length][];
            System.arraycopy(ring, 0, nodes, 0, ring.length);
            System.arraycopy(passage, 0, nodes, ring.length, passage.length);
            double[][] route = routeAround(s, end, nodes, hull, lo, hi);
            if (route == null) continue;
            double t = estimateTime(s, route);
            if (t < bestTime) {
                bestTime = t;
                bestRoute = route;
            }
        }
        return bestRoute != null ? bestRoute : new double[][]{end};
    }

    // Shortest way from s to end through the ring points (ring points past lo..hi are left out), the points after s.
    // Null if there is none
    private static double[][] routeAround(double[] s, double[] end, double[][] ringAll, double[][] hull,
                                          double lo, double hi) {
        java.util.List<double[]> keep = new java.util.ArrayList<>();
        for (double[] q : ringAll) {
            if (q[0] >= lo && q[0] <= hi && q[1] >= lo && q[1] <= hi) keep.add(q);
        }
        double[][] ring = keep.toArray(new double[0][]);
        double ex = end[0], ey = end[1];
        int n = ring.length + 2;
        double[][] nodes = new double[n][];
        nodes[0] = s;
        nodes[1] = new double[]{ex, ey};
        System.arraycopy(ring, 0, nodes, 2, ring.length);
        double[] best = new double[n];
        int[] prev = new int[n];
        boolean[] done = new boolean[n];
        java.util.Arrays.fill(best, Double.POSITIVE_INFINITY);
        java.util.Arrays.fill(prev, -1);
        best[0] = 0;
        for (int iter = 0; iter < n; iter++) {
            int u = -1;
            for (int i = 0; i < n; i++) if (!done[i] && (u < 0 || best[i] < best[u])) u = i;
            if (u < 0 || Double.isInfinite(best[u]) || u == 1) break;
            done[u] = true;
            for (int v = 0; v < n; v++) {
                if (done[v]) continue;
                double d = best[u] + Math.hypot(nodes[v][0] - nodes[u][0], nodes[v][1] - nodes[u][1]);
                if (d < best[v] && !blocked(nodes[u][0], nodes[u][1], nodes[v][0], nodes[v][1], hull)) {
                    best[v] = d;
                    prev[v] = u;
                }
            }
        }
        if (prev[1] < 0) {
            return null;
        }
        java.util.List<double[]> via = new java.util.ArrayList<>();
        for (int v = 1; v > 0; v = prev[v]) {
            via.add(0, nodes[v]);
        }
        return via.toArray(new double[0][]);
    }

    // Speed limit at each point from how sharp the path turns there: radius = the shorter side (at most the
    // lookahead) over the turn, in/s
    private static double[] cornerCaps(double[][] points) {
        double[] caps = new double[points.length];
        java.util.Arrays.fill(caps, Double.POSITIVE_INFINITY);
        for (int i = 1; i + 1 < points.length; i++) {
            double inX = points[i][0] - points[i - 1][0], inY = points[i][1] - points[i - 1][1];
            double outX = points[i + 1][0] - points[i][0], outY = points[i + 1][1] - points[i][1];
            double turn = Math.abs(Math.atan2(inX * outY - inY * outX, inX * outX + inY * outY));
            if (turn > Math.toRadians(2)) {
                double side = Math.min(DRIVE_LOOKAHEAD, Math.min(Math.hypot(inX, inY), Math.hypot(outX, outY)));
                caps[i] = Math.sqrt(DRIVE_CURVE_ACCEL * side / turn);
            }
        }
        return caps;
    }

    // Seconds to drive from first through route from a stop to a stop: top speed forward, ROUTE_ACCEL / ROUTE_DECEL,
    // corner speeds from cornerCaps
    private static double estimateTime(double[] first, double[][] route) {
        double[][] pts = new double[route.length + 1][];
        pts[0] = first;
        System.arraycopy(route, 0, pts, 1, route.length);
        int n = pts.length;
        double[] v = cornerCaps(pts);
        double vMax = SPEED_FORWARD * DRIVE_MAX_POWER;
        v[0] = 0;
        v[n - 1] = 0;
        double[] len = new double[n];
        for (int i = 1; i < n; i++) len[i] = Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
        for (int i = 0; i < n; i++) v[i] = Math.min(v[i], vMax);
        for (int i = n - 2; i >= 0; i--) v[i] = Math.min(v[i], Math.sqrt(v[i + 1] * v[i + 1] + 2 * ROUTE_DECEL * len[i + 1]));
        for (int i = 1; i < n; i++) v[i] = Math.min(v[i], Math.sqrt(v[i - 1] * v[i - 1] + 2 * ROUTE_ACCEL * len[i]));
        double t = 0;
        for (int i = 1; i < n; i++) {
            double v0 = v[i - 1], v1 = v[i], a = ROUTE_ACCEL, d = ROUTE_DECEL, l = len[i];
            // Speeds up, cruises at the top, slows down
            double peak = Math.min(vMax, Math.sqrt((2 * a * d * l + d * v0 * v0 + a * v1 * v1) / (a + d)));
            double up = (peak * peak - v0 * v0) / (2 * a), down = (peak * peak - v1 * v1) / (2 * d);
            t += (peak - v0) / a + (peak - v1) / d + Math.max(0, l - up - down) / Math.max(1, peak);
        }
        return t;
    }

    private int cornerSteps() {
        return Math.max(1, (int) Math.ceil(90 / Math.max(1, HIVE_CURVE_STEP_DEG) - 1e-9));
    }

    // Outline radius out from the HIVE box with round corners, counterclockwise
    private double[][] hiveRing(double radius) {
        int per = cornerSteps();
        double[][] centers = {{HIVE_MAX_X, HIVE_MIN_Y}, {HIVE_MAX_X, HIVE_MAX_Y}, {HIVE_MIN_X, HIVE_MAX_Y},
                {HIVE_MIN_X, HIVE_MIN_Y}};
        double[][] ring = new double[4 * (per + 1)][];
        int k = 0;
        for (int c = 0; c < 4; c++) {
            double a0 = -Math.PI / 2 + c * Math.PI / 2;
            for (int i = 0; i <= per; i++) {
                double a = a0 + Math.PI / 2 * i / per;
                ring[k++] = new double[]{centers[c][0] + radius * Math.cos(a), centers[c][1] + radius * Math.sin(a)};
            }
        }
        return ring;
    }

    // The point, or straight out to HIVE_CLEARANCE + 1 from the HIVE box if it is closer than HIVE_CLEARANCE
    private double[] pushOut(double x, double y) {
        double cx = Math.max(HIVE_MIN_X, Math.min(HIVE_MAX_X, x));
        double cy = Math.max(HIVE_MIN_Y, Math.min(HIVE_MAX_Y, y));
        double dx = x - cx, dy = y - cy, d = Math.hypot(dx, dy);
        if (d >= HIVE_CLEARANCE) {
            return new double[]{x, y};
        }
        if (d < 1e-6) {
            // Inside the box: out its nearest side
            double[] side = {x - HIVE_MIN_X, HIVE_MAX_X - x, y - HIVE_MIN_Y, HIVE_MAX_Y - y};
            int k = 0;
            for (int i = 1; i < 4; i++) if (side[i] < side[k]) k = i;
            dx = k == 0 ? -1 : k == 1 ? 1 : 0;
            dy = k == 2 ? -1 : k == 3 ? 1 : 0;
            cx = k == 0 ? HIVE_MIN_X : k == 1 ? HIVE_MAX_X : x;
            cy = k == 2 ? HIVE_MIN_Y : k == 3 ? HIVE_MAX_Y : y;
            d = 1;
        }
        double out = HIVE_CLEARANCE + 1;
        return new double[]{cx + dx / d * out, cy + dy / d * out};
    }

    // True if the segment goes through a kept clear part of the HIVE ring: the whole ring, or with UNDER_HIVE only
    // its parts left and right of the passage
    private static boolean blocked(double x0, double y0, double x1, double y1, double[][] hull) {
        if (!UNDER_HIVE) {
            return crosses(x0, y0, x1, y1, hull, 0);
        }
        return crosses(x0, y0, x1, y1, hull, -1) || crosses(x0, y0, x1, y1, hull, 1);
    }

    // True if the robot center here is in a kept clear part (closer than HIVE_CLEARANCE to the HIVE box, outside the
    // passage)
    private boolean inBlocked(double x, double y) {
        double[] p = pushOut(x, y);
        boolean close = p[0] != x || p[1] != y;
        return close && !(UNDER_HIVE && x >= UNDER_HIVE_MIN_X && x <= UNDER_HIVE_MAX_X);
    }

    // True if the segment goes through the inside of the convex counterclockwise polygon (touching it is fine).
    // side -1 / 1: only the polygon's part left of UNDER_HIVE_MIN_X / right of UNDER_HIVE_MAX_X, 0: all of it
    private static boolean crosses(double x0, double y0, double x1, double y1, double[][] poly, int side) {
        double t0 = 0, t1 = 1, dx = x1 - x0, dy = y1 - y0;
        if (side != 0) {
            // Inside the half plane while num + den t < 0
            double num = side < 0 ? x0 - UNDER_HIVE_MIN_X + 1e-6 : UNDER_HIVE_MAX_X - x0 + 1e-6;
            double den = side < 0 ? dx : -dx;
            if (Math.abs(den) < 1e-12) {
                if (num >= 0) return false;
            } else {
                double t = -num / den;
                if (den < 0) t0 = Math.max(t0, t);
                else t1 = Math.min(t1, t);
                if (t0 > t1) return false;
            }
        }
        int n = poly.length;
        for (int i = 0; i < n; i++) {
            double ax = poly[i][0], ay = poly[i][1];
            double bx = poly[(i + 1) % n][0], by = poly[(i + 1) % n][1];
            // Outward normal of a counterclockwise edge
            double nx = by - ay, ny = ax - bx;
            double len = Math.hypot(nx, ny);
            if (len < 1e-9) continue;
            nx /= len;
            ny /= len;
            // Inside this edge while num + den t < 0
            double num = nx * (x0 - ax) + ny * (y0 - ay) + 1e-6;
            double den = nx * dx + ny * dy;
            if (Math.abs(den) < 1e-12) {
                if (num >= 0) return false;
            } else {
                double t = -num / den;
                if (den < 0) t0 = Math.max(t0, t);
                else t1 = Math.min(t1, t);
                if (t0 > t1) return false;
            }
        }
        return t1 - t0 > 1e-9;
    }

    private void startPath(double x, double y, double h, double[][] points, double heading, double now) {
        path = points;
        segment = 0;
        endHeading = heading;
        pathLength = 0;
        for (int i = 1; i < points.length; i++) {
            pathLength += Math.hypot(points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1]);
        }
        pathStart = now;
        pathTimeout = DRIVE_TIMEOUT_BASE + pathLength / DRIVE_TIMEOUT_SPEED;
        holdAt = Double.NaN;
        turnDoneAt = DRIVE_TURN_DONE_BEFORE;
        maxPower = DRIVE_MAX_POWER;
        // NaN heading = any end heading
        freeEnd = Double.isNaN(heading);
        heldHeading = Double.NaN;
        // Speed at each corner point
        pathCap = cornerCaps(points);
        // Long paths drive front or back first, whichever turns less at the two ends (like the autos' faceTravel)
        faceTravel = FACE_TRAVEL && pathLength >= FACE_TRAVEL_MIN_LENGTH && points.length >= 2;
        backLeads = false;
        if (faceTravel) {
            int last = points.length - 1;
            double first = Math.atan2(points[1][1] - points[0][1], points[1][0] - points[0][0]);
            double end = Math.atan2(points[last][1] - points[last - 1][1], points[last][0] - points[last - 1][0]);
            double front = turnSize(h, first) + (freeEnd ? 0 : turnSize(end, heading));
            double back = turnSize(h, first + Math.PI) + (freeEnd ? 0 : turnSize(end + Math.PI, heading));
            backLeads = back < front;
        }
        remaining = pathLength;
        planS = planH = null;
        planPending = PLAN_HEADING && !freeEnd && !faceTravel && pathLength > 1e-6;
        unwrappedHeading = lastHeading = h;
    }

    private static double turnSize(double from, double to) {
        return Math.abs(Math.IEEEremainder(to - from, 2 * Math.PI));
    }

    // Heading plan for the path from heading h: planS path inches from the start, planH the heading there (not wrapped,
    // so it can turn the long way). Picks the plan with the least estimated time over a grid of path steps and
    // headings: each step takes the longest of driving it at the speed the path allows there (speeding up, slowing
    // down, corners), driving it at full power at that heading (slower sideways) plus the power the turn takes,
    // and the turn at DRIVE_TURN_MAX_POWER. Headings that bring the robot inside HIVE_CORNER_CLEARANCE of a HIVE
    // corner cost PLAN_CORNER_PENALTY s per inch. Ends at the end heading turnDoneAt before the end
    private void planHeading(double h) {
        double[][] pts = path;
        int n = Math.max(1, (int) Math.ceil(pathLength / Math.max(0.5, PLAN_STEP)));
        double ds = pathLength / n;
        // Sample points along the path, the travel direction of each step, and the speed allowed at each step's middle
        double[] sx = new double[n + 1], sy = new double[n + 1], dirX = new double[n], dirY = new double[n];
        double[] vAt = new double[n];
        int seg = 0;
        double segStart = 0;
        for (int i = 0; i <= n; i++) {
            double s = i * ds;
            double segLen = Math.hypot(pts[seg + 1][0] - pts[seg][0], pts[seg + 1][1] - pts[seg][1]);
            while (seg + 2 < pts.length && s > segStart + segLen) {
                segStart += segLen;
                seg++;
                segLen = Math.hypot(pts[seg + 1][0] - pts[seg][0], pts[seg + 1][1] - pts[seg][1]);
            }
            double f = segLen > 1e-9 ? Math.min(1, (s - segStart) / segLen) : 1;
            sx[i] = pts[seg][0] + f * (pts[seg + 1][0] - pts[seg][0]);
            sy[i] = pts[seg][1] + f * (pts[seg + 1][1] - pts[seg][1]);
        }
        double[] cornerAt = new double[pts.length];
        double along = 0;
        for (int k = 1; k < pts.length; k++) {
            along += Math.hypot(pts[k][0] - pts[k - 1][0], pts[k][1] - pts[k - 1][1]);
            cornerAt[k] = along;
        }
        for (int i = 0; i < n; i++) {
            double dx = sx[i + 1] - sx[i], dy = sy[i + 1] - sy[i], d = Math.hypot(dx, dy);
            dirX[i] = d > 1e-9 ? dx / d : 1;
            dirY[i] = d > 1e-9 ? dy / d : 0;
            double mid = (i + 0.5) * ds;
            double v = Math.min(Math.sqrt(2 * ROUTE_ACCEL * mid), Math.sqrt(2 * ROUTE_DECEL * (pathLength - mid)));
            for (int k = 1; k + 1 < pts.length; k++) {
                if (!Double.isInfinite(pathCap[k])) {
                    double gap = Math.abs(mid - cornerAt[k]);
                    double a = mid < cornerAt[k] ? ROUTE_DECEL : ROUTE_ACCEL;
                    v = Math.min(v, Math.sqrt(pathCap[k] * pathCap[k] + 2 * a * gap));
                }
            }
            vAt[i] = Math.max(3, v);
        }
        // Heading grid: h + (k - half) steps, up to 360 deg either way
        double step = Math.toRadians(Math.max(1, PLAN_HEADING_STEP_DEG));
        int half = (int) Math.round(2 * Math.PI / step);
        int m = 2 * half + 1;
        // End: the end heading, the short or the long way, at the nearest grid heading
        double endShort = Math.IEEEremainder(endHeading - h, 2 * Math.PI);
        int[] endK = {(int) Math.round(endShort / step) + half,
                (int) Math.round((endShort - Math.signum(endShort == 0 ? 1 : endShort) * 2 * Math.PI) / step) + half};
        boolean[] isEnd = new boolean[m];
        for (int k : endK) {
            if (k >= 0 && k < m) isEnd[k] = true;
        }
        int endFrom = (int) Math.ceil((pathLength - turnDoneAt) / ds - 1e-9);
        endFrom = Math.max(1, Math.min(n, endFrom));
        boolean flower = mode == Mode.TO_FLOWER;
        double front = flower ? FLOWER_DOWN_FRONT : SimpleParkBase.ROBOT_FRONT;
        double halfWidth = SimpleParkBase.ROBOT_WIDTH / 2;
        int maxJump = Math.max(1, (int) Math.ceil(Math.toRadians(60) / step));
        double turnRate = Math.toRadians(Math.max(1, DRIVE_TURN_MAX_DPS));
        double turnPower = Math.max(0.05, DRIVE_TURN_MAX_POWER);
        double[] cost = new double[m], next = new double[m];
        int[][] from = new int[n + 1][m];
        java.util.Arrays.fill(cost, Double.POSITIVE_INFINITY);
        cost[half] = 0;
        double[] stepSpeed = new double[2 * m];
        double[] penalty = new double[m];
        for (int i = 0; i < n; i++) {
            // Full power speed along this step at each half grid heading
            for (int q = 0; q < 2 * m - 1; q++) {
                stepSpeed[q] = speedPerPower(dirX[i], dirY[i], h + (q / 2.0 - half) * step) * DRIVE_MAX_POWER;
            }
            boolean endOnly = i + 1 >= endFrom;
            for (int k = 0; k < m; k++) {
                penalty[k] = endOnly && !isEnd[k] ? Double.POSITIVE_INFINITY
                        : cornerPenalty(sx[i + 1], sy[i + 1], h + (k - half) * step, front, halfWidth);
            }
            java.util.Arrays.fill(next, Double.POSITIVE_INFINITY);
            for (int j = 0; j < m; j++) {
                if (Double.isInfinite(cost[j])) continue;
                int lo = Math.max(0, j - maxJump), hi = Math.min(m - 1, j + maxJump);
                for (int k = lo; k <= hi; k++) {
                    if (Double.isInfinite(penalty[k])) continue;
                    double turn = Math.abs(k - j) * step;
                    double fast = stepSpeed[j + k];
                    double t = Math.max(Math.max(ds / Math.min(vAt[i], fast), ds / fast + TURN_KV * turn),
                            Math.max(turn * TURN_KV / turnPower, turn / turnRate));
                    double c = cost[j] + t + penalty[k];
                    if (c < next[k]) {
                        next[k] = c;
                        from[i + 1][k] = j;
                    }
                }
            }
            double[] swap = cost;
            cost = next;
            next = swap;
        }
        int best = -1;
        for (int k = 0; k < m; k++) {
            if (!Double.isInfinite(cost[k]) && (best < 0 || cost[k] < cost[best])) best = k;
        }
        planS = new double[n + 1];
        planH = new double[n + 1];
        if (best < 0) {
            // Nothing fits (a short path with a big turn): the short way, all at the start
            for (int i = 0; i <= n; i++) {
                planS[i] = i * ds;
                planH[i] = i == 0 ? h : h + endShort;
            }
            return;
        }
        for (int i = n, k = best; i >= 0; i--) {
            planS[i] = i * ds;
            planH[i] = h + (k - half) * step;
            if (i > 0) k = from[i][k];
        }
        // The grid end heading is within half a step: the exact one, same turn count
        double exactEnd = h + endShort + Math.round((planH[n] - h - endShort) / (2 * Math.PI)) * 2 * Math.PI;
        for (int i = endFrom; i <= n; i++) {
            planH[i] = exactEnd;
        }
    }

    // PLAN_CORNER_PENALTY s per inch the robot at (x, y, heading h) is inside HIVE_CORNER_CLEARANCE of a HIVE corner
    private static double cornerPenalty(double x, double y, double h, double front, double halfWidth) {
        double cos = Math.cos(h), sin = Math.sin(h), worst = 0;
        for (int c = 0; c < 4; c++) {
            double px = (c < 2 ? HIVE_MIN_X : HIVE_MAX_X) - x, py = (c % 2 == 0 ? HIVE_MIN_Y : HIVE_MAX_Y) - y;
            // Corner in the robot frame: u forward, w left
            double u = px * cos + py * sin, w = -px * sin + py * cos;
            double du = Math.max(0, Math.max(u - front, -SimpleParkBase.ROBOT_BACK - u));
            double dw = Math.max(0, Math.abs(w) - halfWidth);
            worst = Math.max(worst, HIVE_CORNER_CLEARANCE - Math.hypot(du, dw));
        }
        return worst > 0 ? PLAN_CORNER_PENALTY * worst : 0;
    }

    // Planned heading at s path inches from the start
    private double plannedHeading(double s) {
        int n = planS.length - 1;
        if (s <= 0) return planH[0];
        if (s >= planS[n]) return planH[n];
        double ds = planS[1] - planS[0];
        int i = Math.min(n - 1, (int) (s / ds));
        double f = (s - planS[i]) / ds;
        return planH[i] + f * (planH[i + 1] - planH[i]);
    }

    // Field power and turn toward the path's end, true once there. Sets remaining
    private boolean followPath(double x, double y, double h, double[] out) {
        int last = path.length - 1;
        // Closest point on the current segment, moving on once past its end
        double qx = x, qy = y;
        while (true) {
            double ax = path[segment][0], ay = path[segment][1];
            double bx = path[segment + 1][0], by = path[segment + 1][1];
            double len2 = (bx - ax) * (bx - ax) + (by - ay) * (by - ay);
            double t = len2 > 1e-9 ? ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / len2 : 1;
            if (t >= 1 && segment + 1 < last) {
                segment++;
                continue;
            }
            t = Math.max(0, Math.min(1, t));
            qx = ax + t * (bx - ax);
            qy = ay + t * (by - ay);
            break;
        }
        remaining = Math.hypot(path[segment + 1][0] - qx, path[segment + 1][1] - qy);
        for (int i = segment + 1; i < last; i++) {
            remaining += Math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1]);
        }
        // Point DRIVE_LOOKAHEAD further along the path
        double ahead = Math.min(DRIVE_LOOKAHEAD, remaining);
        double lx = qx, ly = qy;
        int i = segment;
        while (true) {
            double bx = path[i + 1][0], by = path[i + 1][1];
            double d = Math.hypot(bx - lx, by - ly);
            if (d >= ahead || i + 1 >= last) {
                double f = d > 1e-9 ? Math.min(1, ahead / d) : 0;
                lx += (bx - lx) * f;
                ly += (by - ly) * f;
                break;
            }
            ahead -= d;
            lx = bx;
            ly = by;
            i++;
        }
        double endX = path[last][0], endY = path[last][1];
        double endDist = Math.hypot(endX - x, endY - y);
        double vx = getVelX(), vy = getVelY();
        double px, py;
        if (endDist < DRIVE_SETTLE_DISTANCE) {
            px = (endX - x) * DRIVE_POSITION_KP - vx * DRIVE_DAMPING;
            py = (endY - y) * DRIVE_POSITION_KP - vy * DRIVE_DAMPING;
            double p = Math.hypot(px, py);
            if (endDist > DRIVE_END_TOLERANCE * 0.5 && p < DRIVE_MIN_POWER && p > 1e-9) {
                px *= DRIVE_MIN_POWER / p;
                py *= DRIVE_MIN_POWER / p;
            }
        } else {
            double dx = lx - x, dy = ly - y;
            double d = Math.hypot(dx, dy);
            if (d < 1e-6) {
                dx = endX - x;
                dy = endY - y;
                d = Math.max(1e-6, Math.hypot(dx, dy));
            }
            dx /= d;
            dy /= d;
            // As fast as it can still stop from at the end, after the loop delay
            double vAlong = vx * dx + vy * dy;
            double late = Math.max(0, vAlong) * DRIVE_LATENCY;
            double v = Math.min(driveStopSpeed(dx, dy, h, remaining - late, 0), speedPerPower(dx, dy, h) * maxPower);
            // A stop on the way (holdAt path inches left)
            if (!Double.isNaN(holdAt) && remaining > holdAt - 0.5) {
                v = Math.min(v, driveStopSpeed(dx, dy, h, remaining - holdAt - late, 0));
            }
            // Slow enough for the corners ahead (about v^2 = corner^2 + stopping speed^2)
            double along = Math.hypot(path[segment + 1][0] - qx, path[segment + 1][1] - qy);
            for (int j = segment + 1; j < last && along < 120; j++) {
                if (!Double.isInfinite(pathCap[j])) {
                    double brake = driveStopSpeed(dx, dy, h, along - late, 0);
                    v = Math.min(v, Math.sqrt(pathCap[j] * pathCap[j] + brake * brake));
                }
                along += Math.hypot(path[j + 1][0] - path[j][0], path[j + 1][1] - path[j][1]);
            }
            // Too fast: brakes harder than the zero power stop it was planned with
            double kp = vAlong > v ? DRIVE_BRAKE_KP : DRIVE_SPEED_KP;
            double power = v / speedPerPower(dx, dy, h) + kp * (v - vAlong);
            power = Math.max(-maxPower, Math.min(maxPower, power));
            px = dx * power;
            py = dy * power;
        }
        double p = Math.hypot(px, py);
        if (p > maxPower) {
            px *= maxPower / p;
            py *= maxPower / p;
        }
        out[0] = px;
        out[1] = py;
        // Heading: the travel direction (front or back) on long paths until TURN_OUT_START, then the end heading
        // Free end: the travel heading all the way, then holds the heading it has at the end
        // Otherwise the end heading, the turn spread over the time left
        // Planned: the plan's heading PLAN_LEAD s ahead, turning at the rate that gets there in that time
        unwrappedHeading += Math.IEEEremainder(h - lastHeading, 2 * Math.PI);
        lastHeading = h;
        if (planPending) {
            planPending = false;
            planHeading(unwrappedHeading);
        }
        double want = endHeading;
        double timeLeft = Math.max(0, remaining - turnDoneAt)
                / Math.max(DRIVE_TURN_REF_SPEED, Math.hypot(vx, vy));
        if (planH != null) {
            double lead = Math.max(DRIVE_TURN_REF_SPEED, Math.hypot(vx, vy)) * PLAN_LEAD;
            double wantU = plannedHeading(pathLength - remaining + lead);
            double planErr = wantU - unwrappedHeading;
            out[2] = pathTurnPower(planErr, PLAN_LEAD, endDist < DRIVE_SETTLE_DISTANCE);
            double endErr = Math.abs(Math.IEEEremainder(endHeading - h, 2 * Math.PI));
            return endDist < DRIVE_END_TOLERANCE && Math.hypot(vx, vy) < DRIVE_END_SPEED
                    && endErr < Math.toRadians(DRIVE_END_HEADING_DEG);
        }
        if (faceTravel && remaining > DRIVE_SETTLE_DISTANCE
                && (freeEnd || 1 - remaining / pathLength < TURN_OUT_START)) {
            want = Math.atan2(ly - y, lx - x) + (backLeads ? Math.PI : 0);
            timeLeft = 0;
        } else if (freeEnd) {
            if (Double.isNaN(heldHeading)) {
                heldHeading = h;
            }
            want = heldHeading;
        }
        double err = Math.IEEEremainder(want - h, 2 * Math.PI);
        out[2] = pathTurnPower(err, timeLeft, endDist < DRIVE_SETTLE_DISTANCE);
        double endErr = freeEnd ? 0 : Math.abs(Math.IEEEremainder(endHeading - h, 2 * Math.PI));
        return endDist < DRIVE_END_TOLERANCE && Math.hypot(vx, vy) < DRIVE_END_SPEED
                && endErr < Math.toRadians(DRIVE_END_HEADING_DEG);
    }

    // Clockwise turn power for a path, like the aim's turn profile: the rate it can still stop from, but no faster
    // than finishing in timeLeft seconds (0 = as fast as it can). Full power only once settling at the end
    private double pathTurnPower(double err, double timeLeft, boolean settling) {
        double rate = 0;
        if (Math.abs(err) >= Math.toRadians(DRIVE_TURN_TOLERANCE_DEG)) {
            double errDeg = Math.toDegrees(Math.abs(err));
            double dps = Math.min(DRIVE_TURN_MAX_DPS,
                    Math.min(Math.sqrt(2 * DRIVE_TURN_DECEL_DPS2 * errDeg), AIM_RATE_PER_DEG * errDeg));
            if (timeLeft > 0) {
                dps = Math.min(dps, Math.max(DRIVE_TURN_MIN_DPS, errDeg / timeLeft));
            }
            rate = Math.signum(err) * Math.toRadians(dps);
        }
        double volts = Math.min(1.6, robot.getShooterVoltageScale());
        double ccw = TURN_KV * volts * rate + TURN_RATE_KP * (rate - getTurnRate());
        if (Math.abs(rate) > Math.toRadians(2)) {
            ccw += Math.signum(rate) * TURN_KS * volts;
        }
        double max = settling ? ROTATE_MAX_POWER : Math.min(ROTATE_MAX_POWER, DRIVE_TURN_MAX_POWER);
        ccw = Math.max(-max, Math.min(max, ccw));
        // Headings grow counterclockwise and rotation power is clockwise
        return -ccw;
    }

    // One shake: SHAKE_DISTANCE to the robot's right, then back. True once both moves are done
    private boolean shake(double x, double y, double h, double now, double[] out) {
        // Robot right is the heading turned 90 deg clockwise
        double offset = shakeStep == 0 ? SHAKE_DISTANCE : 0;
        double tx = shakeX + Math.sin(shakeHeading) * offset;
        double ty = shakeY - Math.cos(shakeHeading) * offset;
        // Sideways only: forward it just keeps pushing into the flower (FLOWER_HOLD_POWER)
        double c = Math.cos(shakeHeading), s = Math.sin(shakeHeading);
        double along = (tx - x) * c + (ty - y) * s;
        double ex = tx - x - along * c, ey = ty - y - along * s;
        if (Math.hypot(ex, ey) < 0.5 || now - shakeStepStart > SHAKE_MOVE_TIMEOUT) {
            shakeStep++;
            shakeStepStart = now;
            if (shakeStep >= 2) {
                return true;
            }
            return false;
        }
        double px = ex * SHAKE_KP, py = ey * SHAKE_KP;
        double p = Math.hypot(px, py);
        if (p > 1) {
            px /= p;
            py /= p;
        }
        out[0] = px + c * FLOWER_HOLD_POWER;
        out[1] = py + s * FLOWER_HOLD_POWER;
        out[2] = getAimRotationPower(Math.IEEEremainder(shakeHeading - h, 2 * Math.PI), 0,
                Math.toRadians(DRIVE_TURN_TOLERANCE_DEG));
        return false;
    }

    // Robot speed along the field direction (dx, dy) per unit of field power, in/s
    private double speedPerPower(double dx, double dy, double h) {
        double f = dx * Math.cos(h) + dy * Math.sin(h);
        double s = dx * Math.sin(h) - dy * Math.cos(h);
        return Math.max(1, f * f * SPEED_FORWARD + s * s * SPEED_STRAFE);
    }

    // Same for the dpad drives, which brake with reverse power: stops in DRIVE_BRAKE_SCALE of the coast distance
    private double driveStopSpeed(double dx, double dy, double h, double distance, double latency) {
        return stopSpeed(dx, dy, h, distance / Math.max(0.2, DRIVE_BRAKE_SCALE), latency);
    }

    // Fastest speed along (dx, dy) that can still stop within distance, from Pedro's braking distance plus latency
    private double stopSpeed(double dx, double dy, double h, double distance, double latency) {
        if (distance <= 0) {
            return 0;
        }
        double f = dx * Math.cos(h) + dy * Math.sin(h);
        double s = dx * Math.sin(h) - dy * Math.cos(h);
        double a = f * f * BRAKE_QUADRATIC_FORWARD + s * s * BRAKE_QUADRATIC_STRAFE;
        double b = f * f * BRAKE_LINEAR_FORWARD + s * s * BRAKE_LINEAR_STRAFE + latency;
        return (-b + Math.sqrt(b * b + 4 * a * distance)) / (2 * a);
    }

    // ---------------- Right bumper turn ----------------

    private boolean rbTurning = false;
    private double rbLastCall = Double.NEGATIVE_INFINITY;

    // Fast turn that stops short instead of past: RB_TURN_POWER until the coast at the measured rate would end within
    // RB_UNDERSHOOT_DEG, then none. A new turn only once it is RB_START_DEG off
    @Override
    protected double travelTurnPower(double error) {
        if (!caydenControls()) {
            return super.travelTurnPower(error);
        }
        double now = System.nanoTime() / 1e9;
        if (now - rbLastCall > 0.15) {
            // New press (or the stick came back over the drive minimum)
            rbTurning = false;
        }
        rbLastCall = now;
        double errDeg = Math.toDegrees(Math.abs(error));
        // Turn rate toward the target, deg/s (headings and getTurnRate are counterclockwise)
        double toward = Math.max(0, Math.toDegrees(getTurnRate()) * Math.signum(error));
        double coast = toward * RB_LATENCY + toward * toward / (2 * Math.max(1, RB_COAST_DECEL_DPS2));
        if (!rbTurning && errDeg > RB_START_DEG) {
            rbTurning = true;
        }
        if (rbTurning && errDeg <= coast + RB_UNDERSHOOT_DEG) {
            rbTurning = false;
        }
        // Clockwise power
        return rbTurning ? -Math.signum(error) * RB_TURN_POWER : 0;
    }

    @Override
    public String getDriveMode() {
        return mode != Mode.NONE ? "auto:" + mode.name().toLowerCase(java.util.Locale.US) : super.getDriveMode();
    }

    // ---------------- Aim, RPM, intake and flower ----------------

    @Override
    protected boolean isAimHeld() {
        return super.isAimHeld() || mode == Mode.SHOOT_HOLD || (mode == Mode.TO_SHOOT && shootAiming);
    }

    // On the way to a shoot spot the flywheel spins up to that spot's RPM (solved at the press), until it aims
    @Override
    protected double getShooterRPM() {
        double rpm = super.getShooterRPM();
        if (mode == Mode.TO_SHOOT && !shootAiming && !Double.isNaN(targetRPM)) {
            return targetRPM;
        }
        return rpm;
    }

    @Override
    public double[] getState() {
        double[] vals = super.getState();
        double now = System.nanoTime() / 1e9;
        boolean lowered = mode == Mode.TO_FLOWER && !Double.isNaN(flowerLoweredAt);
        if (lowered || isFlowerMode() || now < flowerTailUntil) {
            vals[3] = 1;
            // Intake in from the wait at the flower on, g2 a still runs it backwards
            if (!lowered && !g2.a) {
                vals[1] = INTAKE_POWER;
            }
        }
        // g1 left bumper or left stick button: intake in (g2 a still wins)
        if (caydenControls() && (g1.left_bumper || g1.left_stick_button) && !g2.a && vals[1] < INTAKE_POWER) {
            vals[1] = INTAKE_POWER;
        }
        boolean down = vals[3] == 1;
        if (caydenControls()) {
            vals[2] = autoPreload.update(vals[2], down, now);
            telemetry.addData("Auto preload", autoPreload.describe());
        }
        if (flowerDownNow && !down) {
            flowerUpAt = now;
        }
        flowerDownNow = down;
        return vals;
    }

    // ---------------- Wall braking ----------------

    @Override
    protected boolean limitManualDrive(KalmanPositionFilter.FieldPosition position, double[] fieldPower,
                                      double rotate) {
        wallBraking = false;
        wallTurnPush = false;
        if (!caydenControls()) {
            return false;
        }
        double fx = fieldPower[0], fy = fieldPower[1];
        double now = System.nanoTime() / 1e9;
        double x = position.xInches, y = position.yInches, h = position.headingRadians;
        boolean flowerDown = flowerDownNow || now - flowerUpAt < FLOWER_RAISE_SECONDS;
        updateWallGaps(x, y, h, flowerDown, wallGap);
        lastWallX = x;
        lastWallY = y;
        if (wallAvoid) {
            avoidWalls(fieldPower, rotate, h, flowerDown, now);
        }
        if (WALL_CONTACT_LEARN) {
            detectWallContact(x, y, h, flowerDown, fieldPower[0], fieldPower[1], now);
        }
        return fieldPower[0] != fx || fieldPower[1] != fy;
    }

    // Wall braking, turning push off and hug, corner hug. Changes power (field x, y) in place
    private void avoidWalls(double[] power, double rotate, double h, boolean flowerDown, double now) {
        double fx = power[0], fy = power[1];
        double mag = Math.hypot(fx, fy);
        // Stick push toward each wall, for the "already at the wall" pushes
        double stick = Math.min(1, Math.hypot(g1.left_stick_x, g1.left_stick_y));
        double ux = mag > 1e-6 ? fx / mag : 0, uy = mag > 1e-6 ? fy / mag : 0;
        boolean[] ignore = wallIgnoreNow;
        for (int i = 0; i < 4; i++) {
            double toward = stick * (i == 0 ? -ux : i == 1 ? ux : i == 2 ? -uy : uy);
            boolean pressing = toward > WALL_PRESS;
            if (pressing && !wallPressing[i]) {
                // A new push, unless it was let go for less than WALL_REPRESS_SECONDS
                if (now - wallReleasedAt[i] >= WALL_REPRESS_SECONDS) {
                    wallIgnore[i] = wallGap[i] <= WALL_IGNORE_DISTANCE;
                }
            } else if (!pressing && wallPressing[i]) {
                wallReleasedAt[i] = now;
            }
            wallPressing[i] = pressing;
            ignore[i] = wallIgnore[i] && (pressing || now - wallReleasedAt[i] < WALL_REPRESS_SECONDS);
        }

        // Turning: counterclockwise rate from the turn power (the measured one while it coasts), then the fastest
        // speed toward each wall that keeps the turning footprint within WALL_EXTRA of it (negative = push off)
        double ccw, horizon;
        if (Math.abs(rotate) > 0.02) {
            ccw = -Math.signum(rotate) * Math.max(0, Math.abs(rotate) - TURN_KS) / TURN_KV;
            horizon = WALL_TURN_HORIZON;
        } else {
            ccw = getTurnRate();
            horizon = WALL_TURN_COAST;
        }
        java.util.Arrays.fill(turnSpeed, Double.POSITIVE_INFINITY);
        double x = lastWallX, y = lastWallY;
        if (Math.abs(ccw) > Math.toRadians(5)) {
            for (double t = WALL_TURN_STEP; t <= horizon + 1e-9; t += WALL_TURN_STEP) {
                updateWallGaps(x, y, h + ccw * t, flowerDown, futureGap);
                for (int i = 0; i < 4; i++) {
                    // Already past it (pose error or pushed in): only not any further
                    double from = Math.min(0, wallGap[i] + WALL_EXTRA);
                    // It can back off at WALL_TURN_ACCEL before then: v t - a t^2 / 2 <= room then
                    turnSpeed[i] = Math.min(turnSpeed[i],
                            (futureGap[i] + WALL_EXTRA - from) / t + 0.5 * WALL_TURN_ACCEL * t);
                }
            }
        }

        // Back to the wall after a push off
        boolean turning = Math.abs(ccw) > Math.toRadians(5);
        double[] driverToward = {-fx, fx, -fy, fy};
        for (int i = 0; i < 4; i++) {
            hugPower[i] = 0;
            boolean pushing = turnSpeed[i] < 0 && !ignore[i];
            if (pushing && !hugActive[i] && wallGap[i] <= WALL_HUG_MAX_START_GAP) {
                hugActive[i] = true;
                hugGap[i] = Math.max(-WALL_EXTRA, wallGap[i]);
            }
            if (pushing) {
                hugLastPush[i] = now;
            }
            // Keeps touching while it turns, ends once back after the turn
            if (hugActive[i] && (ignore[i] || driverToward[i] < -WALL_HUG_RELEASE
                    || now - hugLastPush[i] > WALL_HUG_TIMEOUT
                    || (!turning && wallGap[i] <= hugGap[i] + 0.1))) {
                hugActive[i] = false;
            }
            if (hugActive[i] && !pushing) {
                hugPower[i] = Math.max(0, Math.min(WALL_HUG_MAX_POWER, WALL_HUG_KP * (wallGap[i] - hugGap[i])));
            }
        }
        // Corner turn: keeps pushing on the side wall it was touching
        if (cornerActive && cornerHug && cornerSide >= 0) {
            hugPower[cornerSide] = Math.max(hugPower[cornerSide], CORNER_HUG_POWER);
        }
        double px = fx, py = fy;
        if (hugPower[1] > 0) px = Math.max(px, hugPower[1]);
        if (hugPower[0] > 0) px = Math.min(px, -hugPower[0]);
        if (hugPower[3] > 0) py = Math.max(py, hugPower[3]);
        if (hugPower[2] > 0) py = Math.min(py, -hugPower[2]);

        double vx = getVelX(), vy = getVelY();
        double[] speedToward = {-vx, vx, -vy, vy};
        double[] powerToward = {-px, px, -py, py};
        double[][] out = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
        double band = Math.max(0.5, WALL_BRAKE_BAND);
        for (int i = 0; i < 4; i++) {
            wallCap[i] = Double.POSITIVE_INFINITY;
            boolean pushing = turnSpeed[i] < 0;
            double v = speedToward[i];
            // Also brakes with the stick let go if it still goes toward the wall
            if (ignore[i] || (powerToward[i] <= 0 && !pushing && v <= WALL_COAST_BRAKE_SPEED)) {
                continue;
            }
            // Speed it may have here to stop at the wall at WALL_DECEL, after the loop delay
            double room = wallGap[i] + WALL_EXTRA - Math.max(0, v) * WALL_LATENCY;
            double allowed = Math.min(Math.sqrt(2 * WALL_DECEL * Math.max(0, room)), turnSpeed[i]);
            double spp = speedPerPower(out[i][0], out[i][1], h);
            double cap;
            if (allowed < 0) {
                // Turning push off
                cap = allowed / spp + WALL_KV * (allowed - v);
            } else {
                // Full power well under the plan, fading to 0 at it, reverse over it (small forward power hardly
                // slows it, so it doesn't count on that)
                double err = allowed - v;
                if (err >= band) {
                    cap = allowed / spp + WALL_KV_UP * err;
                } else if (err >= 0) {
                    cap = (allowed / spp + WALL_KV_UP * band) * err / band;
                } else {
                    cap = WALL_KV * err;
                }
                // Never stops short when pushed toward the wall slowly: creeps on until it touches. Fades out over
                // WALL_CREEP_FADE in/s under WALL_CREEP_SPEED so it doesn't switch on and off there
                if (powerToward[i] > 0 && v < WALL_CREEP_SPEED && turnSpeed[i] >= WALL_CREEP_SPEED) {
                    double fade = Math.min(1, (WALL_CREEP_SPEED - v) / Math.max(0.5, WALL_CREEP_FADE));
                    cap = Math.max(cap, fade * Math.min(Math.min(WALL_CREEP_MAX, powerToward[i]),
                            WALL_CREEP_POWER * SPEED_FORWARD / spp));
                }
            }
            wallCap[i] = Math.max(pushing ? -WALL_TURN_MAX_PUSH : -WALL_MAX_REVERSE, cap);
            if (pushing && wallCap[i] < powerToward[i] && wallCap[i] < 0) {
                wallTurnPush = true;
            }
        }
        double nx = clampAxis(px, wallCap[0], wallCap[1]);
        double ny = clampAxis(py, wallCap[2], wallCap[3]);
        boolean xCut = Math.abs(nx) < Math.abs(px) - 1e-9 && nx * px >= 0;
        boolean yCut = Math.abs(ny) < Math.abs(py) - 1e-9 && ny * py >= 0;
        // Along the wall it keeps the stick's own power, and only rounds up toward the power the braked direction
        // gave up when the stick's part along the wall is near max (WALL_SLIDE_FULL_FROM to WALL_SLIDE_FULL_AT)
        if (xCut && ny == py) {
            ny = clampAxis(slidePower(py, Math.sqrt(Math.max(0, mag * mag - nx * nx))), wallCap[2], wallCap[3]);
        } else if (yCut && nx == px) {
            nx = clampAxis(slidePower(px, Math.sqrt(Math.max(0, mag * mag - ny * ny))), wallCap[0], wallCap[1]);
        }
        if (nx != fx || ny != fy) {
            wallBraking = true;
        }
        power[0] = nx;
        power[1] = ny;
    }

    // Power along the wall while the push into it is braked: the stick's own, rounded up to full only near max
    private static double slidePower(double along, double full) {
        double a = Math.abs(along);
        double span = Math.max(0.01, WALL_SLIDE_FULL_AT - WALL_SLIDE_FULL_FROM);
        double blend = Math.max(0, Math.min(1, (a - WALL_SLIDE_FULL_FROM) / span));
        return Math.signum(along) * Math.max(a, a + blend * (full - a));
    }

    // Pushed against a wall (power toward it, not moving): moves the pose there and learns where the wall is
    private void detectWallContact(double x, double y, double h, boolean flowerDown, double px, double py,
                                   double now) {
        double vx = getVelX(), vy = getVelY();
        for (int i = 0; i < 4; i++) {
            double powerToward = i == 0 ? -px : i == 1 ? px : i == 2 ? -py : py;
            double speedToward = i == 0 ? -vx : i == 1 ? vx : i == 2 ? -vy : vy;
            if (flowerDown) {
                wallContact.clear(i);
                continue;
            }
            if (!wallContact.update(i, powerToward, speedToward, getTurnRate(), wallGap[i], now)) {
                continue;
            }
            // The gap depends on the heading too (a turned robot touches with a corner), so the measurement is
            // gap = +-x (or y) + slope * heading: heading uncertainty counts and the contact can fix the heading
            double inward = i == 0 || i == 2 ? 1 : -1;
            double hX = i < 2 ? inward : 0, hY = i < 2 ? 0 : inward;
            double slope = wallGapHeadingSlope(i, x, y, h);
            double gap = wallGap[i];
            double poseVariance = getPoseScalarVariance(hX, hY, slope);
            boolean first = wallContact.isFirstOfPush(i);
            double variance = first ? WallContact.learn(i, gap, poseVariance)
                    : wallContact.repeatVariance(i, poseVariance);
            if (Double.isNaN(variance)) {
                continue;
            }
            // Touching = the real gap is 0
            correctPoseScalar(hX, hY, slope, -gap, variance);
            wallContact.setVarianceAfter(i, getPoseScalarVariance(hX, hY, slope));
            lastContact = String.format(java.util.Locale.US, "%s wall, pose was %.1f in off", WALL_NAMES[i], gap);
            android.util.Log.i("WallContact", String.format(java.util.Locale.US,
                    "%s wall %s at (%.1f, %.1f, %.0f deg): gap %.2f in +- %.2f, wall shift now %.2f +- %.2f in",
                    WALL_NAMES[i], first ? "contact" : "repeat", x, y, Math.toDegrees(h), gap,
                    Math.sqrt(poseVariance), WallContact.getShift(i), WallContact.getShiftSigma(i)));
        }
    }

    // d(gap to wall i) / d(heading), inches per radian, flower up: how far the touching corner moves toward the wall
    // per radian of turn (about 0 with the side flat on the wall, up to a half length / width when turned)
    private double wallGapHeadingSlope(int wall, double x, double y, double h) {
        final double d = 0.01;
        nominalWallGaps(x, y, h + d, false, slopeGaps);
        double plus = slopeGaps[wall];
        nominalWallGaps(x, y, h - d, false, slopeGaps);
        return (plus - slopeGaps[wall]) / (2 * d);
    }
    private final double[] slopeGaps = new double[4];

    private static final String[] WALL_NAMES = {"-x", "+x", "-y", "+y"};
    // Intake heading that faces each wall
    private static final double[] FACE_WALL = {Math.PI, 0, -Math.PI / 2, Math.PI / 2};
    private final double[] cornerToward = new double[4];

    // Corner turn: driving into a corner it turns to face the end wall with the intake, side flat on the other
    @Override
    protected double manualTurnAssist(KalmanPositionFilter.FieldPosition position, double[] fieldPower,
                                      boolean allowed) {
        lastWallX = position.xInches;
        lastWallY = position.yInches;
        if (!allowed || !caydenControls() || !wallAvoid || !cornerTurnOn) {
            cornerActive = false;
            cornerTurnDone = false;
            return Double.NaN;
        }
        double fx = fieldPower[0], fy = fieldPower[1];
        double h = position.headingRadians;
        double now = System.nanoTime() / 1e9;
        boolean flowerDown = flowerDownNow || now - flowerUpAt < FLOWER_RAISE_SECONDS;
        updateWallGaps(position.xInches, position.yInches, h, flowerDown, cornerGap);
        double[] toward = cornerToward;
        toward[0] = -fx;
        toward[1] = fx;
        toward[2] = -fy;
        toward[3] = fy;
        if (cornerActive || cornerTurnDone) {
            // Still heading into the same corner, a bit of slack on the start limits
            boolean keep = toward[cornerEnd] >= CORNER_STICK_END && cornerGap[cornerEnd] <= CORNER_END_GAP + 6
                    && cornerGap[cornerSide] <= CORNER_SIDE_GAP + 3 && toward[cornerSide] >= -0.2;
            if (!keep) {
                cornerActive = false;
                cornerTurnDone = false;
            }
        }
        if (!cornerActive && !cornerTurnDone) {
            int end = -1, side = -1;
            for (int e = 0; e < 4; e++) {
                if (toward[e] < CORNER_STICK || cornerGap[e] > CORNER_END_GAP) {
                    continue;
                }
                int first = e < 2 ? 2 : 0;
                for (int s = first; s < first + 2; s++) {
                    if (cornerGap[s] > CORNER_SIDE_GAP || toward[s] < -0.1) {
                        continue;
                    }
                    // Diagonal into the corner: slides on the closer wall, faces the other
                    if (toward[s] >= CORNER_STICK && cornerGap[s] > cornerGap[e]) {
                        continue;
                    }
                    if (side < 0 || cornerGap[s] < cornerGap[side]) {
                        end = e;
                        side = s;
                    }
                }
            }
            if (end < 0) {
                return Double.NaN;
            }
            cornerEnd = end;
            cornerSide = side;
            cornerActive = true;
            cornerHug = cornerGap[side] <= CORNER_HUG_GAP;
        }
        if (cornerTurnDone) {
            return Double.NaN;
        }
        double tolerance = Math.toRadians(CORNER_TOLERANCE_DEG);
        double error = Math.IEEEremainder(FACE_WALL[cornerEnd] - h, 2 * Math.PI);
        if (Math.abs(error) <= tolerance) {
            cornerActive = false;
            cornerTurnDone = true;
            return Double.NaN;
        }
        double p = getAimRotationPower(error, 0, tolerance);
        return Math.max(-CORNER_TURN_MAX_POWER, Math.min(CORNER_TURN_MAX_POWER, p));
    }
    // Pose of this loop's hand driving, for the turning footprint
    private double lastWallX, lastWallY;

    // Power along one axis, at most capPlus toward the + wall and capMinus toward the - wall
    private static double clampAxis(double power, double capMinus, double capPlus) {
        if (power > capPlus) power = capPlus;
        if (-power > capMinus) power = -capMinus;
        return power;
    }

    // Inches from the robot (and its lowered flower intake) to each wall. With the flower down the intake also
    // stops at the posts at the bottom of a field flower
    // The walls are where wall contacts put them (WallContact's learned shift)
    private void updateWallGaps(double x, double y, double h, boolean flowerDown, double[] wallGap) {
        nominalWallGaps(x, y, h, flowerDown, wallGap);
        for (int i = 0; i < 4; i++) {
            wallGap[i] += WallContact.getShift(i);
        }
    }

    // Same from the field drawing
    private void nominalWallGaps(double x, double y, double h, boolean flowerDown, double[] wallGap) {
        double halfWidth = SimpleParkBase.ROBOT_WIDTH / 2;
        double lo = SimpleParkBase.WALL_INSET, hi = 144 - SimpleParkBase.WALL_INSET;
        // Robot frame
        footprint(-SimpleParkBase.ROBOT_BACK, flowerDown ? FLOWER_DOWN_FRONT : SimpleParkBase.ROBOT_FRONT,
                halfWidth, h);
        wallGap[0] = x + boxMinX - lo;
        wallGap[1] = hi - (x + boxMaxX);
        wallGap[2] = y + boxMinY - lo;
        wallGap[3] = hi - (y + boxMaxY);
        if (!flowerDown) {
            return;
        }
        // Lowered intake only, against the post boxes: -x and +y walls at the low span, +x and -y at the high span
        footprint(SimpleParkBase.ROBOT_FRONT, FLOWER_DOWN_FRONT, FLOWER_DOWN_HALF_WIDTH, h);
        double postLo = lo + FLOWER_POST_DEPTH, postHi = hi - FLOWER_POST_DEPTH;
        if (overlaps(y + boxMinY, y + boxMaxY, FLOWER_POST_LOW_MIN, FLOWER_POST_LOW_MAX)) {
            wallGap[0] = Math.min(wallGap[0], x + boxMinX - postLo);
        }
        if (overlaps(y + boxMinY, y + boxMaxY, FLOWER_POST_HIGH_MIN, FLOWER_POST_HIGH_MAX)) {
            wallGap[1] = Math.min(wallGap[1], postHi - (x + boxMaxX));
        }
        if (overlaps(x + boxMinX, x + boxMaxX, FLOWER_POST_HIGH_MIN, FLOWER_POST_HIGH_MAX)) {
            wallGap[2] = Math.min(wallGap[2], y + boxMinY - postLo);
        }
        if (overlaps(x + boxMinX, x + boxMaxX, FLOWER_POST_LOW_MIN, FLOWER_POST_LOW_MAX)) {
            wallGap[3] = Math.min(wallGap[3], postHi - (y + boxMaxY));
        }
    }

    // Field x / y extent (from the robot center) of the robot-frame rectangle back..front, +-halfWidth at heading h
    private double boxMinX, boxMaxX, boxMinY, boxMaxY;
    private void footprint(double back, double front, double halfWidth, double h) {
        double cos = Math.cos(h), sin = Math.sin(h);
        for (int i = 0; i < 4; i++) {
            double f = i < 2 ? front : back;
            double l = i % 2 == 0 ? halfWidth : -halfWidth;
            // Robot left is the heading turned 90 deg counterclockwise
            double cx = f * cos - l * sin, cy = f * sin + l * cos;
            if (i == 0) {
                boxMinX = boxMaxX = cx;
                boxMinY = boxMaxY = cy;
            } else {
                boxMinX = Math.min(boxMinX, cx);
                boxMaxX = Math.max(boxMaxX, cx);
                boxMinY = Math.min(boxMinY, cy);
                boxMaxY = Math.max(boxMaxY, cy);
            }
        }
    }

    private static boolean overlaps(double a0, double a1, double b0, double b1) {
        return a1 > b0 && a0 < b1;
    }

    private void showTelemetry(boolean g2Held) {
        if (autoPark) {
            String p;
            if (mode == Mode.TO_PARK) {
                p = String.format(java.util.Locale.US, "driving to the %s spot, %.0f in left", parkRight ? "right" : "left",
                        remaining);
            } else if (mode == Mode.PARKED || parkSkipped) {
                p = lastResult;
            } else {
                double start = MATCH_SECONDS - PARK_STOP_EARLY - parkEstimate - PARK_START_MARGIN;
                p = String.format(java.util.Locale.US, "%s spot (%s)%s", parkRight ? "right" : "left",
                        caydenControls() ? "g2 left stick left / right, down = hold" : "g2 b switches",
                        Double.isNaN(parkEstimate) ? "" : String.format(java.util.Locale.US, ", starts at about %.0f s", start));
            }
            telemetry.addData("Auto park", p);
        }
        if (!caydenControls()) {
            return;
        }
        String m;
        switch (mode) {
            case TO_FLOWER: m = String.format(java.util.Locale.US, "to flower, %.0f in left%s", remaining,
                    Double.isNaN(flowerLoweredAt) ? "" : ", lowering"); break;
            case FLOWER_IN: m = "driving into the flower"; break;
            case FLOWER_PRESS: m = "pressing on until it touches"; break;
            case FLOWER_SHAKE: m = "shake"; break;
            case TO_SHOOT: m = String.format(java.util.Locale.US, "to shoot spot, %.0f in left%s", remaining,
                    shootAiming ? ", aiming" : ""); break;
            case TO_MIRROR: m = String.format(java.util.Locale.US, "mirror, %.0f in left", remaining); break;
            default: m = lastResult; break;
        }
        telemetry.addData("Dpad drive", (m.isEmpty() ? "none" : m) + (g2Held ? " (g2 holding)" : ""));
        telemetry.addData("Wall avoid", "%s, corner turn %s%s", wallAvoid ? "on (g1 y = off)" : "OFF (g1 y = on)",
                cornerTurnOn ? "on (g1 x = off)" : "OFF (g1 x = on)", cornerActive ? ", TURNING" : "");
        if (debugTelemetry) {
            telemetry.addData("Wall gaps", "-x %.1f +x %.1f -y %.1f +y %.1f%s", wallGap[0], wallGap[1], wallGap[2],
                    wallGap[3], wallTurnPush ? ", TURN PUSH" : wallBraking ? ", BRAKING" : "");
            telemetry.addData("Wall shifts", "-x %.1f +x %.1f -y %.1f +y %.1f, last contact %s",
                    WallContact.getShift(0), WallContact.getShift(1), WallContact.getShift(2), WallContact.getShift(3),
                    lastContact.isEmpty() ? "none" : lastContact);
        }
    }
}
