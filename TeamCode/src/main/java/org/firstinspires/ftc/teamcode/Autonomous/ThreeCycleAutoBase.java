package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.paths.interpolator.PiecewiseInterpolator;
import com.pedropathing.utils.Angle;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Shooter.SweepShotConfig;
import org.firstinspires.ftc.teamcode.Autonomous.Essentials.Constants;
import org.firstinspires.ftc.teamcode.Limelight.HiveTracker;
import org.firstinspires.ftc.teamcode.Shooter.AutoShootCheck;
import org.firstinspires.ftc.teamcode.Shooter.ShotCalculator;
import org.firstinspires.ftc.teamcode.Shooter.ShotCounter;
import org.firstinspires.ftc.teamcode.TeleOp.TeleOpData;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import android.util.Log;

import org.firstinspires.ftc.teamcode.IntakeJamGuard;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.Supplier;

public abstract class ThreeCycleAutoBase extends OpMode {
    protected Follower follower;
    // Every loop's drive numbers, saved on stop (DriveLog)
    private DriveLog driveLog;
    protected AutoMechanisms mechanisms;
    protected Timer pathTimer, opModeTimer;
    // Saved HIVE state from the Limelight, null if the Limelight isn't there
    protected HiveTracker hive;
    private List<LynxModule> hubs = new ArrayList<>();

    public enum PathState {
        SHOOT_PRELOAD1,
        SHOOT_POS1_SHOOT_POS_1_1,
        SHOOT_POS1_1_INTAKE_POS,
        INTAKE1,
        INTAKE_POS_SHOOT_POS2,
        SHOOT_PRELOAD2,
        PRE_SHOOT_POS2_SHOOT_POS2,
        INTAKE2,
        // Volley 3 flower: shake, then back to the volley 2 spot
        FLOWER3_PICKUP,
        FLOWER3_TO_SHOOT,
        SHOOT_PRELOAD3,
        SHOOT_POS2_PARK_POS,
        DONE,
        // Pickup from the flower on the park wall (ExtraLoad, and after a return volley)
        EXTRA_APPROACH,
        EXTRA_INTAKE,
        EXTRA_PICKUP,
        // Back to the first shoot pose to shoot there again (GardenCycle)
        RETURN_TO_SHOOT1,
        SHOOT_RETURN,
        // BackSide autos only
        WAIT_FOR_TIP,
        // Out from the wall after volley 1 so the flower can lower, then on to pre-shoot pose 2
        BACK_TO_LOWER,
        BACK_LOWER_WAIT,
        BACK_TO_PICKUP,
        // Back at the first shoot pose but its CELL tipped: around the HIVE to pre-shoot pose 2 for volley 2
        TIPPED_TO_SHOOT2,
        // ExtraLoadWall only: to the park wall in line with the park pose, back to pre-shoot pose 2, shoot if the CELL is seen
        WALL_APPROACH,
        WALL_INTAKE,
        WALL_PICKUP,
        WALL_BACK_OUT,
        WALL_TO_SHOOT2,
        SHOOT_WALL,
        // ExtraLoad / ExtraLoadWall: CELL not seen up at one spot, around the HIVE to the other spot and shoot there
        CROSS_TO_OTHER_SPOT,
        SHOOT_CROSS,

        MOVE
    }

    // Shooting timings (seconds)
    // Only the first volley waits for spin up, the flywheel then stays on for the whole auto
    // The first volley feeds once the flywheel has held its RPM for SPIN_UP_SETTLE_TIME, timed from auto start.
    // Never before MIN_SPIN_UP_TIME, always by SPIN_UP_TIME. Lower MIN until the first ball starts falling short
    protected static final double MIN_SPIN_UP_TIME = 0.5;
    protected static final double SPIN_UP_TIME = 4.7;
    // Flywheel counts as at speed within this many RPM of the target, 4 = one RPM reading step (3.13)
    protected static final double RPM_TOLERANCE = 4;
    protected static final double SPIN_UP_SETTLE_TIME = 0.3;
    // Later volleys feed once the RPM is within RPM_TOLERANCE (volley 3 can use a different RPM than volley 2),
    // or after this many seconds
    protected static final double MAX_RPM_WAIT = 1.0;
    // false = later volleys feed right away, the flywheel is already primed to their set RPM on the drive there
    protected static final boolean WAIT_FOR_RPM_LATER_VOLLEYS = false;
    // Keep feeding from volley 2 through the flower pickup into volley 3, no stop in between
    // Off: the flower is picked up square to the wall, balls fed there would miss
    protected static final boolean FEED_THROUGH_2_TO_3 = false;
    // How long each volley feeds before it jiggles. 2026-12-08: volley 1 4.4 -> 4.0, volley 2 3.8 -> 4.0,
    // volley 3 5.2 -> 4.8 (that time went to JIGGLE_WAIT_TIME). The return volley kept at 3.8
    // 2026-12-12: all scaled by 94/192 for the faster transfer servo (4.0, 4.0, 4.8, 3.8 before)
    protected static final double FEED_TIME_1 = 2.0;
    protected static final double FEED_TIME_2 = 2.0;
    protected static final double FEED_TIME_3 = 2.4;
    // One flower's worth of balls like volley 2
    protected static final double FEED_TIME_RETURN = 1.9;

    // A volley ends early once this many balls are counted from flywheel RPM dips (Shooter/ShotCounter)
    protected static final int BALLS_PER_VOLLEY = 4;
    // When the feed time runs out first, move right and back once to shake loose a stuck ball, then wait for it
    protected static final boolean JIGGLE_ENABLED = true;
    // Moves this far to the robot's right, then the same back to the left, no back and forth
    protected static final double JIGGLE_DISTANCE = 3;
    // The first shake of a volley also moves this far forward (intake end) on its move right, and stays there
    protected static final double SHAKE_FORWARD = 0.1;
    // Max seconds per jiggle move, cut short is fine: the move back starts from wherever it got to. 2026-12-09: 0.6 -> 0.4 -> 0.25
    protected static final double JIGGLE_MOVE_TIMEOUT = 0.25;
    // 2026-12-19: at the volley 3 and extra flowers, before the shake it drives on forward at FLOWER_PRESS_POWER until
    // the pods show it under FLOWER_CONTACT_SPEED in/s for FLOWER_CONTACT_TIME s (touching), at most
    // FLOWER_PRESS_TIMEOUT s or FLOWER_PRESS_MAX_TRAVEL in. The 12-18 drive logs had every path end within ~1 in of
    // the pose by odometry, so a short stop is the pose being off from the real wall, not the path tolerance.
    // The shake is then centered FLOWER_HOLD_IN in past where it touched, so the hold keeps pushing in
    protected static final double FLOWER_PRESS_POWER = 0.3;
    protected static final double FLOWER_CONTACT_SPEED = 1.5;
    protected static final double FLOWER_CONTACT_TIME = 0.06;
    protected static final double FLOWER_PRESS_TIMEOUT = 0.5;
    protected static final double FLOWER_PRESS_MAX_TRAVEL = 5;
    protected static final double FLOWER_HOLD_IN = 0.75;
    // Then feeds this long at most, the volley ends as soon as another ball is counted. 2026-12-08: 1.0 -> 1.4 -> 1.7
    // 2026-12-12: 1.7 -> 0.9, faster transfer servo
    protected static final double JIGGLE_WAIT_TIME = 0.9;

    // ---------------- Limelight relocalize before each volley ----------------
    // At each shoot pose the robot reads its pose from the HIVE tags before feeding. With the tags in view the
    // follower pose is corrected, then the robot turns where it stands to the corrected aim heading and the RPM moves
    // with the distance change. It doesn't drive back onto the planned pose (shoot pose 2 is against the wall).
    // No tags in view = shoots as before after a short look. relocalizeBefore() turns it off per volley
    // Off: it waited up to 1 s before each volley and moved the set RPM with the aim math
    protected static final boolean RELOCALIZE_BEFORE_SHOT = false;
    // Frames averaged for one correction
    protected static final int RELOCALIZE_SAMPLES = 3;
    // Gives up after this many frames without a pose and none with one (tags not in view), or after this long
    protected static final int RELOCALIZE_GIVE_UP_FRAMES = 3;
    protected static final double RELOCALIZE_MAX_TIME = 0.4;
    // Frames taken while the robot moves faster than this are skipped, in/s and deg/s
    protected static final double RELOCALIZE_MAX_SPEED = 2;
    protected static final double RELOCALIZE_MAX_TURN_DEG = 10;
    // The frames have to agree this closely with their average or the correction is skipped, inches and degrees
    protected static final double RELOCALIZE_MAX_SPREAD = 1.5;
    protected static final double RELOCALIZE_MAX_HEADING_SPREAD_DEG = 3;
    // A correction bigger than this is more likely a bad read than drift, so it is skipped, inches and degrees
    protected static final double RELOCALIZE_MAX_JUMP = 8;
    protected static final double RELOCALIZE_MAX_HEADING_JUMP_DEG = 8;
    // Also take the heading from the Limelight (false keeps the Pinpoint heading)
    protected static final boolean RELOCALIZE_HEADING = true;
    // Most the RPM can move from the planned volley RPM
    protected static final double RELOCALIZE_MAX_RPM_CHANGE = 10;
    // Turn to the corrected aim heading until within this, or for at most this long
    protected static final double REAIM_TOLERANCE_DEG = 1;
    protected static final double REAIM_TIMEOUT = 0.6;

    // ---------------- Teleop's auto shoot check ----------------
    // Feeds only while teleop's check (Shooter/AutoShootCheck) says a ball fed now goes in, also between balls.
    // false = the old timing: feed once at speed, then the whole feed time
    // Off: the auto uses its set RPMs and headings only, the check paused before and between balls
    protected static final boolean USE_SHOOT_CHECK = false;
    // After the old timing would feed, waits at most this long for the check, then feeds the rest of the volley
    // without it (the check may never pass at a hand tuned pose). Also the longest pause between balls
    protected static final double SHOOT_CHECK_MAX_WAIT = 0.5;
    // Same speed smoothing as teleop (WorkingBotButtonMap), seconds
    protected static final double VELOCITY_SMOOTHING_TIME = 0.03;
    protected static final double ACCELERATION_SMOOTHING_TIME = 0.09;

    // Flywheel RPM for the preload volley, the RPM for volleys 2 and 3 is set per alliance (getShot2RPM / getShot3RPM)
    // 192 went in a little above center (2026-12-04)
    protected static final double FIRST_SHOT_RPM = 191;

    // Pinpoint farther than this from the start pose before the first path gets the start pose written again.
    // 2026-12-07 GardenCycleRedRightPark (play 0.67 s after init) drove into the wall on its first path
    protected static final double START_POSE_TOLERANCE = 1.0;
    protected static final double START_HEADING_TOLERANCE_DEG = 2.0;
    // The SDK Pinpoint driver keeps its last x / y when a read jumps more than 5000 mm (197 in) from it, and the
    // driver lives on between op modes. 2026-12-10: teleop ended with the Pinpoint at y -82 in, the auto wrote 132 in
    // (214 in away), every read was thrown out, y stayed -82 and the first path drove into the wall (twice, fixed
    // only by a restart). So the start pose is written at most this far from the last read per axis, inches
    protected static final double PINPOINT_MAX_WRITE_STEP = 150;

    // Wait this long before trusting follower.isBusy() after starting a path
    protected static final double MIN_PATH_TIME = 0.1;

    // Max seconds per path before moving on (only there so a stuck path can't hang the auto)
    protected static final double SHOOT1_TO_SHOOT1_1_TIMEOUT = 3.0;
    protected static final double SHOOT1_1_TO_INTAKE_TIMEOUT = 5.0;
    protected static final double INTAKE_TO_SHOOT2_TIMEOUT = 8.0;
    protected static final double PRE_SHOOT2_TO_SHOOT2_TIMEOUT = 2.0;
    protected static final double FLOWER3_INTAKE_TIMEOUT = 2.0;
    protected static final double FLOWER3_TO_SHOOT_TIMEOUT = 2.0;
    // Volley 3 is shot this many inches closer to the wall than pre-shoot pose 2 (2026-12-13)
    protected static final double SHOOT3_WALL_SHIFT = 0.2;
    // Volley 3 flower approach pose is this far straight behind the flower pose
    protected static final double FLOWER3_APPROACH_DISTANCE = 6;
    // The intake never stops until this many volleys are done
    protected static final int INTAKE_ON_VOLLEYS = 3;
    // After this many volleys the intake is off driving to the extra flower or to park (2026-12-19)
    protected static final int INTAKE_OFF_AFTER_VOLLEYS = 4;
    protected static final double SHOOT2_TO_PARK_TIMEOUT = 6.0;
    protected static final double RETURN_TO_SHOOT1_TIMEOUT = 5.0;
    protected static final double BACK_TO_PICKUP_TIMEOUT = 3.0;
    protected static final double BACK_TO_LOWER_TIMEOUT = 2.0;
    // BackSide: inches farther from the wall than the first shot where the flower is lowered (too close to lower there)
    protected static final double FLOWER_ROOM = 9;
    // Seconds standing still there while the flower comes down
    protected static final double FLOWER_LOWER_TIME = 0.4;
    // Garden to volley 2: the flower lowers once y (the axis the HIVE tips along) gets this close to the wall ahead,
    // so it is down with this much room between the robot and the wall
    protected static final double FLOWER_WALL_CLEARANCE = 10;
    // Speed toward that wall there, in/s. 7 runs 2026-12-04 to 12-07: 44-47 in the 0.4 s before the robot is 34 in out
    protected static final double SHOOT2_WALL_SPEED = 46;
    // About a loop before the servo gets the command
    protected static final double FLOWER_COMMAND_LAG = 0.05;
    protected static final double TIPPED_TO_SHOOT2_TIMEOUT = 8.0;
    // Back at the first shoot pose, a CELL state older than this counts as not seen
    protected static final double HIVE_SEEN_MAX_AGE = 0.5;
    protected static final double EXTRA_APPROACH_TIMEOUT = 5.0;
    protected static final double WALL_APPROACH_TIMEOUT = 5.0;
    // Seconds after volley 3 ends before the flower raises, driving to the wall or to park. It hit the volley 3 flower
    // raising earlier. 2026-12-12: wall 0.15 -> 0.4 -> 1.0, park 0.5 -> 1.0
    protected static final double VOLLEY3_FLOWER_RAISE_DELAY = 1.0;
    // Inches the drive away from the wall pickup goes before it starts turning
    protected static final double WALL_TURN_HOLD = 8;
    protected static final double WALL_INTAKE_TIMEOUT = 2.0;
    protected static final double WALL_TO_SHOOT2_TIMEOUT = 6.0;
    // ExtraLoad return volley / ExtraLoadWall wall volley: looks this long for our CELL up, then goes to the other spot
    protected static final double CROSS_LOOK_TIME = 0.5;
    // No time to go around: waits here for our CELL up at most this long (from getting here), then parks
    protected static final double NO_CROSS_MAX_WAIT = 1.0;
    // Average speed around the HIVE to the other spot, in/s, plus time for the turns at the ends. Guessed, check PathReport
    protected static final double CROSS_AVG_SPEED = 35;
    protected static final double CROSS_TURN_TIME = 0.5;
    protected static final double CROSS_TIMEOUT = 8.0;
    protected static final double EXTRA_INTAKE_TIMEOUT = 2.0;
    // Extra flower approach pose is this far straight behind the intake end pose, so the robot finishes turning
    // away from the wall and then drives forward into the flower
    protected static final double EXTRA_APPROACH_DISTANCE = 12;
    // ExtraLoadWall lane: the robot's side toward the y = 0 wall (Blue, the park wall's left) stays WALL_LANE_CLEARANCE
    // from the tile seam nearest that wall at the park wall, room for a robot (18 in max) against the wall past the seam
    protected static final double WALL_LANE_SEAM = SimpleParkBase.WALL_INSET + (144 - 2 * SimpleParkBase.WALL_INSET) / 6;
    protected static final double WALL_LANE_CLEARANCE = 0.4;
    // Blue wall pickup center y, 34.26 (Red 144 - this)
    protected static final double WALL_LANE_Y = WALL_LANE_SEAM + WALL_LANE_CLEARANCE + SimpleParkBase.ROBOT_WIDTH / 2;
    // Wall approach pose this far behind the wall pose: robot is in the lane before any of it is within 18 in of the
    // wall, from there in and back out straight (checked with a footprint sim 2026-12-19)
    protected static final double WALL_APPROACH_DISTANCE = 18;
    // Back out from the wall counts as done once this close to the approach pose, goes on without stopping
    protected static final double WALL_BACK_OUT_DONE = 1.0;
    protected static final double WALL_BACK_OUT_TIMEOUT = 2.0;
    // Wall to the first shoot pose starts toward this control: WALL_STRAFE_OUT off the wall, WALL_STRAFE_UP away from
    // the seam (wall clear 0.3 in, seam never under 0.4 in, footprint sim 2026-12-19)
    protected static final double WALL_STRAFE_OUT = 8;
    protected static final double WALL_STRAFE_UP = 20;

    // Old fixed park deadline, only SafeAuto's ParkTransfer still uses it
    protected static final double PARK_DEADLINE = 27.3;
    // Parked by this auto time at the latest. Not parked by then: drive and mechanisms off, pose saved for teleop
    protected static final double PARK_END_TIME = 29.7;
    // Park drive time estimate: PARK_TIME_BASE + length / PARK_SPEED, a little over the 2026-12-12 hub logs
    // (pre-shoot 2 61 in 1.9-2.5 s, extra flower 47 in 2.1 s, first shoot pose right park 96 in 2.9-3.0 s, left 124 in 3.3-3.4 s)
    // 2026-12-13: 1.1 s + 40 in/s -> 1.65 s + 70 in/s, long parks left ~1.5 s early. Fits the slowest logged
    // drives (61 and 124 in), none under: 47 in 2.32 s, 61 in 2.52 s, 96 in 3.02 s, 124 in 3.42 s
    protected static final double PARK_TIME_BASE = 1.65;
    protected static final double PARK_SPEED = 70;
    // Seconds between working the deadline out again while the robot moves
    protected static final double PARK_DEADLINE_UPDATE = 0.25;
    // Last worked out deadline, the planned pose and auto time it was for
    private double parkDeadline = PARK_DEADLINE;
    // Past PARK_END_TIME, the drive is off
    private boolean endStopped = false;
    private Pose parkDeadlineHere;
    private double parkDeadlineTime = -1;
    // Sent to park by the deadline while at a flower: the intake keeps going this long into the park drive with the
    // flower down, then the flower goes up and the transfer preloads for TRANSFER_TAIL_TIME (2026-12-11 driver: the
    // late Blue runs left the extra flower after 0.25 s and the intake stopped)
    protected static final double PARK_INTAKE_TIME = 1.0;
    // Auto time that intake started, -1 when not
    private double parkIntakeStart = -1;

    // Leaving the extra flower, it is raised this much later than the other flowers
    protected static final double EXTRA_FLOWER_RAISE_EXTRA = 0.5;
    // Seconds to sit at the flower with the intake running, raise if balls are left behind
    protected static final double INTAKE1_TIME = 0.1; // 2026-12-12: 0.5 -> 0.1, driver's call to save time
    // Park wall pickup (ExtraLoadWall)
    protected static final double EXTRA_PICKUP_TIME = 0.5;
    // At the extra load flower and the volley 3 flower from arrival, shake included. 2026-12-12: 1.2 -> 1.05 -> 0.65
    // 2026-12-13: 0.65 -> 0.95. 2026-12-19: 0.95 -> 0.85, the flower press (FLOWER_PRESS_) now gets it to the wall
    protected static final double EXTRA_FLOWER_TIME = 0.85;
    // Leaving a flower the intake keeps running this long into the drive away (no longer wait at the flower)
    protected static final double INTAKE_TAIL_TIME = 0.5;
    // Leaving the garden flower: intake off this far into the drive, the preload ends at GARDEN_PRELOAD_END
    protected static final double GARDEN_INTAKE_TAIL_TIME = 1.0; // 2026-12-12: 0.8 -> 1.0
    protected static final double GARDEN_PRELOAD_END = 0.55;
    // Leaving a flower, it is raised this many seconds into the drive away, same time the intake stops
    protected static final double FLOWER_RAISE_DELAY = INTAKE_TAIL_TIME;
    // The transfer spins for the last this many seconds of an intake, unless it already spins
    // 192 rpm servo: 0.35 x 94/192, plus 10% for spinning up
    protected static final double TRANSFER_TAIL_TIME = 0.19;
    // Driving to a flower with no balls the transfer spins so no extra ball is kept (overpossession), stopping this
    // many inches from the pickup end pose so the flower's balls stay in. Guessed
    protected static final double EMPTY_TRANSFER_STOP_DISTANCE = 10;
    // How close to its end the intake path has to get before it counts as done (Pedro default is 0.025)
    protected static final double INTAKE_END_T = 0.01;

    // Face the direction of travel in the middle of the intake to shoot 2 path (false = old linear heading)
    protected static final boolean FACE_TRAVEL_TO_SHOOT2 = true;
    // Same for every other path at least FACE_TRAVEL_MIN_LENGTH inches long (not the flower intake path).
    // The robot drives with its front or its back leading, whichever needs less turning. false = old linear heading
    protected static final boolean FACE_TRAVEL = true;
    protected static final double FACE_TRAVEL_MIN_LENGTH = 30;
    // Turn to the travel direction by this much of the path, and start turning to the end heading here
    protected static final double TURN_IN_END = 0.25;
    // Was 0.7: the turn-out then took up to 0.8 of the wheel power at 31-37 in/s. Later = more of it while braking
    protected static final double TURN_OUT_START = 0.8;
    // Brake distance scale on paths to the volley 2 spot. 2026-12-18: at Constants' 0.7 it braked ~1.5 in later and
    // went 0.3-0.8 in past the spot, intaking the flower there. 1 = as tuned (stopped 0-0.4 in short)
    protected static final double SHOOT2_BRAKE_SCALE = 1.0;

    protected PathState pathState;

    // Path for this state already handed to the follower
    private boolean pathStarted = false;
    // Times the start pose had to be written to the Pinpoint again
    private int startPoseWrites = 0;
    // Volley state, reset on every state change: when feeding started
    private double feedStartTime = -1;
    // Auto time the flywheel got within RPM_TOLERANCE of its target, -1 while it isn't
    private double atSpeedSince = -1;
    // Made once the mechanisms exist, it reads the flywheel current
    private ShotCounter shotCounter;
    // Shots already written to the ShotDetected log this volley
    private int lastLoggedShots = 0;
    // Jiggle state for the current volley, jiggleStartTime < 0 until it starts
    private double jiggleStartTime = -1;
    private double jiggleMoveTime;
    private int jiggleShots;
    private int jiggleMove;
    private double jiggleWaitStart;
    private Pose jiggleCenter;
    // Forward move of the current shake, and whether this volley already moved forward
    private double jiggleForward;
    private boolean movedForward;
    // Flower press: still pressing on, slow (touching) since (-1 = not), pose it started from
    private boolean pressingFlower = false;
    private double pressSlowSince = -1;
    private Pose pressStartPose;
    // Limelight relocalize state for the current volley, reset on every state change
    private enum RelocalizeStage { LOOKING, REAIMING, DONE }
    private RelocalizeStage relocalizeStage = RelocalizeStage.LOOKING;
    private double relocalizeStartTime = -1;
    private int relocalizeCount;
    private int relocalizeEmptyFrames;
    private final double[] relocalizeDx = new double[RELOCALIZE_SAMPLES];
    private final double[] relocalizeDy = new double[RELOCALIZE_SAMPLES];
    private final double[] relocalizeDh = new double[RELOCALIZE_SAMPLES];
    private double reaimHeading;
    private double reaimStartTime;
    // Added to this volley's RPM after a correction
    private double rpmCorrection = 0;
    // Teleop's auto shoot check and its state for the current volley
    private final AutoShootCheck shootCheck = new AutoShootCheck();
    // Old timing ready since, check not passing since (-1 while it passes), check given up for this volley
    private double oldReadySince = -1;
    private double checkWaitSince = -1;
    private boolean checkGivenUp = false;
    // Seconds actually fed this volley, and the last runShoot() time
    private double fedTime = 0;
    private double lastShootTime = -1;
    // Heading the robot holds for this volley after a Limelight correction, NaN = the planned pose's
    private double volleyHeading = Double.NaN;
    // Smoothed field speed (in/s), acceleration (in/s^2) and turn rate (rad/s), like teleop
    private double velX, velY, accelX, accelY, turnRate;
    private double lastVelocityTime = -1;
    private double lastLogTime = 0;
    // Reused for the ShotRPM log line
    private final StringBuilder shotLogLine = new StringBuilder(96);
    // Planned pose the robot is at or last drove to, paths that can start from different places start from here
    protected Pose here;
    // Extra flower already picked up
    protected boolean extraDone = false;
    // Seconds at the extra flower with the intake running, the same in every auto
    protected double getExtraPickupTime() { return EXTRA_FLOWER_TIME; }
    // Seconds at the volley 3 flower, BackSide waits longer
    protected double getFlower3PickupTime() { return EXTRA_FLOWER_TIME; }
    // The extra flower end pose is set at the wall, so the intake drive can stall against it short of the end.
    // Counts as there when this close, this slow, after the minimum time (instead of the 2 s timeout)
    protected static final double WALL_STALL_DISTANCE = 2.0;
    protected static final double WALL_STALL_SPEED = 2.0;
    protected static final double WALL_STALL_MIN_TIME = 0.4;
    private boolean stoppedAtWall(Pose end) {
        Pose p = follower.pose();
        return pathTimer.seconds() > WALL_STALL_MIN_TIME
                && Math.hypot(p.x() - end.x(), p.y() - end.y()) < WALL_STALL_DISTANCE
                && follower.velocity().linSpeed() < WALL_STALL_SPEED;
    }
    // Volley 2 just ended and the feed keeps going into volley 3
    private boolean feedingThrough = false;
    // Balls shot while feeding through count for volley 3, so its counter isn't reset when it starts
    private boolean countingThrough = false;
    // Raise the flower FLOWER_RAISE_DELAY into the next state (the drive away from it)
    private boolean flowerRaisePending = false;
    // Seconds into the drive away that pending raise happens
    private double flowerRaiseDelay = FLOWER_RAISE_DELAY;
    // Auto time the drive away from a flower started, -1 when not in the intake tail
    private double intakeTailStart = -1;
    // The intake tail is leaving the garden flower (GARDEN_INTAKE_TAIL_TIME)
    private boolean gardenTail = false;
    // Garden tail done: intake stays off until the next state
    private boolean intakeOffForDrive = false;
    // Other shoot spot and the path around the HIVE to it (CROSS_TO_OTHER_SPOT)
    private Pose crossTarget;
    private Path crossPath;
    // Going around started at the park wall pickup, so the first shoot pose can still go on to pre-shoot pose 2
    private boolean crossFromWall = false;
    // Our CELL here was read moving since this state started
    private boolean sawMovingHere = false;
    // waitOrCross found no time to go around, so it only waits here for our CELL up
    private boolean noTimeToCross = false;
    // ExtraLoadWall: our CELL was read moving or down while waiting at the wall
    private boolean wallSawTip = false;
    // Parking from the extra flower: the intake stays on until the robot is parked
    private boolean intakeUntilParked = false;
    // Park drive started from a spot where it picks up balls (flower, garden, wall): only then the intake stays on
    private boolean parkFromPickup = false;
    private int volleysDone = 0;
    // Time in the state the flower shake ended, -1 while shaking
    private double flowerShakeDone = -1;
    // Transfer already preloaded at the extra flower, so the drive away doesn't run it again
    private boolean preloaded = false;
    // The intake tail runs the transfer preload. Off leaving the wall: the balls are already up there and it shot one
    private boolean tailPreload = true;
    // Park drive started right after volley 3, the flower raises VOLLEY3_FLOWER_RAISE_DELAY into it
    private boolean parkFromVolley3 = false;
    // All balls shot and no flower picked up since
    private boolean empty = false;

    // Numbers for each finished path, shown on telemetry
    private final List<String> pathReports = new ArrayList<>();
    private double statLastTime, statDistance, statMaxSpeed, statTurnTime, statOffPathTime, statBrakeTime;

    // Abstract pose getters to be implemented by Red/Blue subclasses
    protected abstract Pose getShootPose1();
    protected abstract Pose getShootPose1_0();
    protected abstract Pose getShootPose1_1();
    protected abstract Pose getIntakePose();
    protected abstract Pose getIntakeControl();
    protected abstract Pose getPreShootPose2();
    // Volley 3 flower, square to the wall
    protected abstract Pose getFlowerPose();
    protected abstract Pose getShoot2Control();
    protected abstract Pose getShoot2Control2();
    protected abstract Pose getParkPose();
    protected abstract Pose getParkControl();
    // Extra flower on the park wall: drive to the approach pose, then intake into the end pose
    protected abstract Pose getExtraApproachPose();
    protected abstract Pose getExtraIntakeEndPose();
    // Park from the extra flower curves through this so the robot can turn away from the wall
    protected abstract Pose getExtraParkControl();
    // Around the HIVE on the park wall side from the first shoot pose to pre-shoot pose 2, when its CELL tipped
    protected abstract Pose getTippedControl1();
    protected abstract Pose getTippedControl2();
    // Park from the first shoot pose goes around the park wall side of the HIVE through these
    protected abstract Pose getShoot1ParkControl1();
    protected abstract Pose getShoot1ParkControl2();
    // RPM for volleys 2 and 3, both shot at pre-shoot pose 2
    protected abstract double getShot2RPM();
    protected abstract double getShot3RPM();
    protected abstract boolean isRed();

    // ---------------- Hooks the other autos change ----------------

    protected Pose getStartPose() { return getShootPose1(); }

    // Where the preload volley and the return volleys are shot from
    protected Pose getFirstShotPose() { return getShootPose1_0(); }

    // BackSide: halfway from the first shot to pre-shoot pose 2, FLOWER_ROOM farther from the wall, turned for pre-shoot 2
    protected Pose getBackLowerPose() {
        Pose shot = getFirstShotPose();
        Pose pre = getPreShootPose2();
        double away = isRed() ? -FLOWER_ROOM : FLOWER_ROOM;
        return new Pose((shot.x() + pre.x()) / 2, shot.y() + away, pre.heading());
    }

    // Robot center distance from the volley 2 wall where the flower starts lowering, 44.6 in (Blue y 44.6, Red y 99.4)
    protected double shoot2LowerWallDistance() {
        double h = getPreShootPose2().heading();
        // Front corner toward the wall at the pre-shoot 2 heading, 12.5 in
        double reach = SimpleParkBase.ROBOT_FRONT * Math.abs(Math.sin(h))
                + SimpleParkBase.ROBOT_WIDTH / 2 * Math.abs(Math.cos(h));
        return SimpleParkBase.WALL_INSET + FLOWER_WALL_CLEARANCE + reach
                + SHOOT2_WALL_SPEED * (FLOWER_LOWER_TIME + FLOWER_COMMAND_LAG);
    }

    // Robot center y from the wall pre-shoot pose 2 is next to (y = 0 Blue, y = 144 Red)
    private double shoot2WallDistance() {
        double y = follower.pose().y();
        return isRed() ? 144 - y : y;
    }

    protected double getFirstShotRPM() { return FIRST_SHOT_RPM; }

    protected PathState getFirstState() { return PathState.MOVE; }

    protected PathState afterFirstVolley() { return PathState.SHOOT_POS1_SHOOT_POS_1_1; }

    // Go back and shoot at the first shoot pose when its CELL is still up after the garden pickup
    protected boolean returnIfNotTipped() { return true; }

    // Back at the first shoot pose and its CELL tipped: go around to the other side (false = wait for it to be up)
    // Off: the three cycle never comes back here, GardenCycle waits for the CELL
    protected boolean goAroundIfTipped() { return false; /* returnIfNotTipped(); */ }

    // Back at the first shoot pose and its CELL not seen lately: count it as down until it is read up
    protected boolean assumeDownIfUnseen() { return false; }

    // Safe autos don't need it
    protected boolean usesLimelight() { return true; }

    // After the garden pickup: always on to the other side (pre-shoot pose 2), no check if the first shoot CELL tipped
    protected PathState afterGardenIntake() {
        // Old Limelight check: back to the first shoot pose if its CELL was still up
        // if (!returnIfNotTipped() || hive == null) {
        //     return PathState.INTAKE_POS_SHOOT_POS2;
        // }
        // // Recheck right before deciding, the saved state is kept if the tags aren't in view
        // hive.check();
        // int state = hive.getState(getFirstShotPose().y());
        // Log.i("ThreeCycleAutoBase", "first shoot CELL is " + HiveTracker.name(state) + " after the garden pickup");
        // return state == HiveTracker.UP ? PathState.RETURN_TO_SHOOT1 : PathState.INTAKE_POS_SHOOT_POS2;
        return PathState.INTAKE_POS_SHOOT_POS2;
    }

    // ExtraLoad and BackSide right park go to the extra flower instead
    protected PathState afterThirdVolley() {
        return PathState.SHOOT_POS2_PARK_POS;
    }

    // After a return volley, pick up the extra flower if it hasn't been yet, otherwise park
    protected PathState afterReturnShot() {
        return extraDone ? PathState.SHOOT_POS2_PARK_POS : PathState.EXTRA_APPROACH;
    }

    // GardenCycle goes back to shoot instead
    protected PathState afterExtraPickup() {
        return PathState.SHOOT_POS2_PARK_POS;
    }

    // Volleys that wait for the CELL they shoot at to be up
    protected boolean waitForUpBefore(PathState shot) {
        return shot == PathState.SHOOT_RETURN || shot == PathState.SHOOT_CROSS;
    }

    // ExtraLoad: at the return volley, CELL not seen up in CROSS_LOOK_TIME (and not moving) = around to pre-shoot pose 2
    protected boolean crossIfNotUp() { return false; }

    // ExtraLoad: the drive back from the extra flower faces travel like the other long paths
    protected boolean faceTravelOnReturn() { return false; }

    // ExtraLoadWall: back from the extra flower to shoot only if it gets there and shoots by the park deadline
    protected boolean returnOnlyIfTime() { return false; }

    // Seconds at the garden flower with the intake running
    protected double getGardenIntakeTime() { return INTAKE1_TIME; }

    // GardenCycle: intake off on arriving back at the shoot pose for volley 2
    protected boolean stopIntakeAtReturn() { return false; }

    protected boolean isSecondVolley() { return volleysDone == 1; }

    // Seconds the return volley waits at the shoot pose before it can feed
    protected double getReturnSettleTime() { return 0; }

    // Volleys that check the Limelight first. Return false for a shoot pose where the tags are never in view
    protected boolean relocalizeBefore(PathState shot) {
        return true;
    }


    // Leave the extra flower this long after the shake, infinite = wait out getExtraPickupTime
    protected double getExtraAfterShakeTime() { return Double.POSITIVE_INFINITY; }

    // ExtraLoadWall: intake end pose at the park wall, null = never goes there
    protected Pose getWallPose() { return null; }
    protected Pose getWallApproachPose() { return behind(getWallPose(), WALL_APPROACH_DISTANCE); }
    // Seconds at the wall after the pickup before driving off
    protected double getWallWaitTime() { return 0; }
    // Above 0: seconds at the wall (from getting there) watching our CELL. Read tipping = goes on right away to the first
    // shoot pose, not tipped by then = back to pre-shoot pose 2. Replaces getWallWaitTime and wallGardenFirst
    protected double getWallTipWaitTime() { return 0; }
    // From the wall: true = first shoot pose first, false = straight back to pre-shoot pose 2
    protected boolean wallGardenFirst() { return true; }
    // At pre-shoot pose 2 from the wall, CELL not seen up: true = around to the first shoot pose, false = park
    protected boolean wallShotCrosses() { return true; }

    // Volley 2 spot to the extra flower curves through this when set, null = straight line
    protected Pose getExtraApproachControl() { return null; }
    // Seconds into the drive to the extra flower before the flower lowers, infinite = at the approach pose
    protected double getExtraLowerDelay() { return Double.POSITIVE_INFINITY; }

    // ---------------- Paths ----------------

    // Paths are built from the robot's actual position when their state starts
    // Heading comes from the planned pose so it never wraps the long way

    protected Pose fromActual(Pose nominal) {
        Pose p = follower.pose();
        return new Pose(p.x(), p.y(), nominal.heading());
    }

    protected Path lineTo(Pose nominalStart, Pose end) {
        Pose start = fromActual(nominalStart);
        return withHeading(line(start, end), start, end);
    }

    protected Path curveTo(Pose nominalStart, Pose control, Pose end) {
        Pose start = fromActual(nominalStart);
        return withHeading(curve(start, control, end), start, end);
    }

    protected Path curveTo(Pose nominalStart, Pose control1, Pose control2, Pose end) {
        Pose start = fromActual(nominalStart);
        return withHeading(curve(start, control1, control2, end), start, end);
    }

    // Long paths face the travel direction, short ones turn evenly from start to end
    private Path withHeading(Path path, Pose start, Pose end) {
        if (FACE_TRAVEL && path.curve.length() >= FACE_TRAVEL_MIN_LENGTH) {
            return faceTravel(path, start, end);
        }
        return path.linear(start, end);
    }

    // Has to get closer to the flower than a normal path before it counts as done.
    // Keeps the even turn so the intake comes at the flower straight
    protected Path buildIntakePath() {
        Pose start = fromActual(getShootPose1_1());
        Pose end = getIntakePose();
        return curve(start, getIntakeControl(), end).linear(start, end)
                .with(Constants.foresightConfig.parametricTConstraint.at(INTAKE_END_T));
    }

    protected Path buildShoot2Path() {
        Pose start = fromActual(getIntakePose());
        Pose end = getPreShootPose2();
        Path path = curve(start, getShoot2Control(), end);
        if (!FACE_TRAVEL_TO_SHOOT2) {
            return path.linear(start, end);
        }
        return faceTravel(path, start, end);
    }

    protected Path buildTippedShoot2Path() {
        Pose start = fromActual(getFirstShotPose());
        Pose end = getPreShootPose2();
        return faceTravel(curve(start, getTippedControl1(), getTippedControl2(), end), start, end);
    }

    // Mecanum is fastest driving straight forward or back, so turn to the travel direction, drive, then turn to the
    // end heading. Front or back leads, whichever needs less turning at the two ends
    protected Path faceTravel(Path path, Pose start, Pose end) {
        return faceTravel(path, start, end, 0);
    }

    // Same, but keeps the start heading for the first holdEnd of the path (no turning there)
    protected Path faceTravel(Path path, Pose start, Pose end, double holdEnd) {
        double turnInEnd = Math.max(TURN_IN_END, holdEnd + TURN_IN_END);
        double turnInHeading = path.curve.tangent(path.curve.parameter(turnInEnd)).theta();
        double turnOutHeading = path.curve.tangent(path.curve.parameter(TURN_OUT_START)).theta();
        double frontTurn = turnSize(start.heading(), turnInHeading) + turnSize(turnOutHeading, end.heading());
        double backTurn = turnSize(start.heading(), turnInHeading + Math.PI)
                + turnSize(turnOutHeading + Math.PI, end.heading());
        Interpolator middle = Interpolator.tangent;
        if (backTurn < frontTurn) {
            middle = BACK_TANGENT;
            turnInHeading += Math.PI;
            turnOutHeading += Math.PI;
        }
        PiecewiseInterpolator heading = Interpolator.piecewise();
        if (holdEnd > 0) {
            heading = heading.until(holdEnd, Interpolator.linear(start.heading(), start.heading()));
        }
        return path.heading(heading
                .until(turnInEnd, Interpolator.linear(start.heading(), turnInHeading))
                .until(TURN_OUT_START, middle)
                .until(1.0, Interpolator.linear(turnOutHeading, end.heading())));
    }

    // Back toward the travel direction. Pedro's tangent.reverse() isn't geometric, so inside a piecewise it would
    // read the tangent at the wrong spot on a curve
    private static final Interpolator BACK_TANGENT =
            Interpolator.geometric((curve, t) -> Angle.normalize(curve.tangent(t).theta() + Math.PI));

    // Radians of turning from one heading to the other the short way
    private static double turnSize(double from, double to) {
        return Math.abs(Math.IEEEremainder(to - from, 2 * Math.PI));
    }

    // Pose this far straight behind the given pose, same heading
    protected static Pose behind(Pose pose, double distance) {
        return new Pose(pose.x() - Math.cos(pose.heading()) * distance,
                pose.y() - Math.sin(pose.heading()) * distance, pose.heading());
    }

    protected static boolean samePlace(Pose a, Pose b) {
        return Math.abs(a.x() - b.x()) < 0.01 && Math.abs(a.y() - b.y()) < 0.01;
    }

    // Park from wherever the robot is: away from the wall from the extra flower, around the HIVE from the three
    // cycle first shoot pose, a straight line from the BackSide first shoot side, otherwise the shared park curve
    protected Path buildParkPath() {
        return buildParkPath(here, fromActual(here));
    }

    // Park path picked by the planned pose the robot was last at (from), starting at start
    private Path buildParkPath(Pose from, Pose start) {
        Pose end = getParkPose();
        if (samePlace(from, getExtraIntakeEndPose()) || samePlace(from, getExtraApproachPose())) {
            return withHeading(curve(start, getExtraParkControl(), end), start, end);
        }
        // From the wall straight back toward the approach pose first, turning at the wall would leave the lane
        Pose wall = getWallPose();
        if (wall != null && (samePlace(from, wall) || samePlace(from, getWallApproachPose()))) {
            Path path = curve(start, getWallApproachPose(), end);
            double hold = Math.min(0.5, WALL_TURN_HOLD / path.curve.length());
            return path.heading(Interpolator.piecewise()
                    .until(hold, Interpolator.linear(start.heading(), start.heading()))
                    .until(1.0, Interpolator.linear(start.heading(), end.heading())));
        }
        // A straight line from here ran into the HIVE
        if (samePlace(from, getShootPose1()) || samePlace(from, getShootPose1_0())) {
            return withHeading(curve(start, getShoot1ParkControl1(), getShoot1ParkControl2(), end), start, end);
        }
        if (samePlace(from, getStartPose()) || samePlace(from, getFirstShotPose())) {
            return withHeading(line(start, end), start, end);
        }
        return withHeading(curve(start, getParkControl(), end), start, end);
    }

    // Park deadline for a park drive from planned pose from, starting at start: parked by PARK_END_TIME
    protected double parkDeadlineFrom(Pose from, Pose start) {
        double length = buildParkPath(from, start).curve.length();
        return PARK_END_TIME - PARK_TIME_BASE - length / PARK_SPEED;
    }

    // Park deadline for parking from where the robot is now, worked out every PARK_DEADLINE_UPDATE seconds
    private double getParkDeadline() {
        double now = opModeTimer.seconds();
        if (parkDeadlineHere != here || now - parkDeadlineTime >= PARK_DEADLINE_UPDATE) {
            parkDeadline = parkDeadlineFrom(here, fromActual(here));
            parkDeadlineHere = here;
            parkDeadlineTime = now;
        }
        return parkDeadline;
    }

    // Park deadline once the robot is at this planned pose
    private double parkDeadlineAt(Pose spot) {
        return parkDeadlineFrom(spot, spot);
    }

    private Pose getFlowerApproachPose() { return behind(getFlowerPose(), FLOWER3_APPROACH_DISTANCE); }

    // Pre-shoot pose 2 moved SHOOT3_WALL_SHIFT toward its wall (y = 0 Blue, y = 144 Red)
    protected Pose getShootPose3() {
        Pose p = getPreShootPose2();
        return new Pose(p.x(), p.y() + (isRed() ? SHOOT3_WALL_SHIFT : -SHOOT3_WALL_SHIFT), p.heading());
    }

    // To the extra flower, out toward the park wall first from the volley 2 spot when there is a control
    protected Path buildExtraApproachPath() {
        Pose control = getExtraApproachControl();
        if (control != null && samePlace(here, getPreShootPose2())) {
            return curveTo(here, control, getExtraApproachPose());
        }
        return lineTo(here, getExtraApproachPose());
    }

    // Back to the first shoot pose. From the extra flower one even turn, facing travel turned there and back
    protected Path buildReturnPath() {
        // ExtraLoad drives it facing travel like the other long paths
        if (!samePlace(here, getExtraIntakeEndPose()) || faceTravelOnReturn()) {
            return lineTo(here, getFirstShotPose());
        }
        Pose start = fromActual(here);
        Pose end = getFirstShotPose();
        return line(start, end).linear(start, end);
    }

    // Wall approach pose (after the back out) straight to pre-shoot pose 2, no turning for the first WALL_TURN_HOLD
    protected Path buildWallToShoot2Path() {
        Pose start = fromActual(here);
        Pose end = getPreShootPose2();
        Path path = line(start, end);
        if (!FACE_TRAVEL || path.curve.length() < FACE_TRAVEL_MIN_LENGTH) {
            return path.linear(start, end);
        }
        return faceTravel(path, start, end, Math.min(0.5, WALL_TURN_HOLD / path.curve.length()));
    }

    // Around the park wall side of the HIVE between the first shoot pose and pre-shoot pose 2 (a straight line hits it)
    protected Path buildCrossPath(Pose target) {
        Pose start = fromActual(here);
        // From the park wall pickup up the park wall side to the first shoot pose. Strafes away from the seam and a little
        // off the wall first and only turns after WALL_TURN_HOLD, turning against the wall hit it
        Pose wall = getWallPose();
        if (wall != null && samePlace(here, wall) && samePlace(target, getFirstShotPose())) {
            Pose off = behind(wall, WALL_STRAFE_OUT);
            Pose strafe = new Pose(off.x(), off.y() + (isRed() ? -WALL_STRAFE_UP : WALL_STRAFE_UP));
            Path path = curve(start, strafe, getTippedControl1(), target);
            return faceTravel(path, start, target, Math.min(0.5, WALL_TURN_HOLD / path.curve.length()));
        }
        boolean toShoot2 = samePlace(target, getPreShootPose2());
        Pose c1 = toShoot2 ? getTippedControl1() : getTippedControl2();
        Pose c2 = toShoot2 ? getTippedControl2() : getTippedControl1();
        return faceTravel(curve(start, c1, c2, target), start, target);
    }

    // Seconds a path should take at CROSS_AVG_SPEED, turns included
    private static double driveTime(Path path) {
        return path.curve.length() / CROSS_AVG_SPEED + CROSS_TURN_TIME;
    }

    // Extra flower picked up by the park deadline if it goes from here now
    private boolean hasTimeForExtra() {
        double t = driveTime(buildExtraApproachPath()) + EXTRA_APPROACH_DISTANCE / CROSS_AVG_SPEED
                + getExtraPickupTime();
        return opModeTimer.seconds() + t <= parkDeadlineAt(getExtraIntakeEndPose());
    }

    // Back to the first shoot pose and the return volley done by the park deadline if it goes from here now
    private boolean hasTimeForReturn() {
        return opModeTimer.seconds() + driveTime(buildReturnPath()) + FEED_TIME_RETURN
                <= parkDeadlineAt(getFirstShotPose());
    }

    // After the last volley: the extra flower if not picked up yet and there is time, otherwise park
    private PathState extraOrPark() {
        if (!extraDone && hasTimeForExtra()) {
            return PathState.EXTRA_APPROACH;
        }
        return PathState.SHOOT_POS2_PARK_POS;
    }

    // Before a volley: true while it waits for our CELL here. Not seen up in CROSS_LOOK_TIME: around the HIVE to the
    // other spot. A moving CELL keeps it here (movingGoes false) or sends it right away (movingGoes true).
    // Only starts around if it gets there and shoots by the park deadline, so no park starts beside the HIVE
    private boolean waitOrCross(Pose other, double otherFeedTime, boolean movingGoes) {
        if (hive == null) {
            return false;
        }
        double y = follower.pose().y();
        boolean seenNow = hive.secondsSinceSeen(y) < pathTimer.seconds();
        if (seenNow && hive.isUp(y)) {
            return false;
        }
        mechanisms.spinUpFlywheel(volleyRPM(pathState));
        if (seenNow && hive.getState(y) == HiveTracker.MOVING) {
            sawMovingHere = true;
        }
        boolean go = movingGoes ? sawMovingHere || pathTimer.seconds() >= CROSS_LOOK_TIME
                : !sawMovingHere && pathTimer.seconds() >= CROSS_LOOK_TIME;
        if (noTimeToCross) {
            double t = pathTimer.seconds();
            if (t >= NO_CROSS_MAX_WAIT) {
                Log.i("ThreeCycleAutoBase", String.format(Locale.US, "CELL not up in %.1fs, parking", t));
                setPathState(PathState.SHOOT_POS2_PARK_POS);
            }
            return true;
        }
        if (!go) {
            return true;
        }
        Log.i("ThreeCycleAutoBase", "CELL " + HiveTracker.name(hive.getState(y)) + " here");
        // No other spot: park, the balls are still in, so the extra flower would be over possession
        if (other == null) {
            setPathState(PathState.SHOOT_POS2_PARK_POS);
        } else if (!startCross(other, otherFeedTime)) {
            // No time to go around: keeps looking here up to NO_CROSS_MAX_WAIT, shoots if it reads up, then parks.
            // 2026-12-18 15:34 run parked at once with ~2 s left and no volley 4
            noTimeToCross = true;
            Log.i("ThreeCycleAutoBase", "no time to go around, looking for our CELL up here");
        }
        return true;
    }

    // Around the HIVE to the other spot if it gets there and shoots by the park deadline there, false if no time
    private boolean startCross(Pose other, double otherFeedTime) {
        Path path = buildCrossPath(other);
        double eta = opModeTimer.seconds() + driveTime(path) + otherFeedTime;
        if (eta > parkDeadlineAt(other)) {
            Log.i("ThreeCycleAutoBase", String.format(Locale.US,
                    "no time to go around the HIVE (there and shot by %.1fs, deadline there %.1fs)",
                    eta, parkDeadlineAt(other)));
            return false;
        }
        Log.i("ThreeCycleAutoBase", String.format(Locale.US, "going around the HIVE (est. %.1fs, %.0f in)",
                driveTime(path), path.curve.length()));
        Pose wall = getWallPose();
        crossFromWall = wall != null && samePlace(here, wall);
        crossTarget = other;
        crossPath = path;
        setPathState(PathState.CROSS_TO_OTHER_SPOT);
        return true;
    }

    // RPM of the volley at the other spot
    private double crossRPM() {
        return crossTarget != null && samePlace(crossTarget, getFirstShotPose()) ? getFirstShotRPM() : getShot2RPM();
    }

    // Starts the path once, then returns true when it is done or timed out
    protected boolean runPath(Supplier<Path> pathSupplier, double timeout) {
        if (!pathStarted) {
            follower.follow(pathSupplier.get());
            pathStarted = true;
            statLastTime = pathTimer.seconds();
            statDistance = statMaxSpeed = statTurnTime = statOffPathTime = statBrakeTime = 0;
            Log.i(pathState.toString(), "path started");
            return false;
        }
        double t = pathTimer.seconds();
        updatePathStats(t);
        boolean timedOut = t > timeout;
        boolean done = (t > MIN_PATH_TIME && !follower.isBusy()) || timedOut;
        if (done) reportPath(t, timedOut);
        return done;
    }

    // Same as runPath, and saves the end pose as where the robot is
    protected boolean runPathTo(Supplier<Path> pathSupplier, Pose end, double timeout) {
        if (samePlace(end, getPreShootPose2())) {
            Supplier<Path> plain = pathSupplier;
            pathSupplier = () -> plain.get().with(
                    Constants.foresightConfig.linearBrakeCoefficients.at(Constants.linearBrake(SHOOT2_BRAKE_SCALE)),
                    Constants.foresightConfig.quadraticBrakeCoefficients.at(Constants.quadraticBrake(SHOOT2_BRAKE_SCALE)));
        }
        boolean done = runPath(pathSupplier, timeout);
        if (done) here = end;
        return done;
    }

    private void updatePathStats(double t) {
        double dt = t - statLastTime;
        statLastTime = t;
        double speed = follower.velocity().linSpeed();
        statDistance += speed * dt;
        statMaxSpeed = Math.max(statMaxSpeed, speed);
        if (follower.following() && follower.algorithm() instanceof Foresight) {
            Foresight foresight = (Foresight) follower.algorithm();
            // Past these errors Pedro spends power on turning / getting back on the path instead of driving
            if (Math.abs(foresight.headingError()) > Math.toRadians(11.25)) statTurnTime += dt;
            if (Math.abs(foresight.translationalError()) > 2.5) statOffPathTime += dt;
            if (foresight.isBraking()) statBrakeTime += dt;
        }
    }

    private void reportPath(double t, boolean timedOut) {
        String report = String.format(Locale.US,
                "%s %.1fs avg %.0f max %.0f in/s turning %.0f%% off path %.0f%% braking %.0f%%%s",
                pathState, t, statDistance / t, statMaxSpeed,
                100 * statTurnTime / t, 100 * statOffPathTime / t, 100 * statBrakeTime / t,
                timedOut ? " TIMED OUT" : "");
        Log.i("PathReport", report);
        pathReports.add(report);
    }

    // ---------------- Shooting ----------------

    // No volleys left: PARK_RPM, coasting down to it instead of braking
    protected void parkFlywheel() {
        mechanisms.setFlywheelBrake(false);
        mechanisms.spinUpFlywheel(AutoMechanisms.PARK_RPM);
    }

    // Spins the flywheel to the RPM of the next volley, volley 3's as soon as volley 2 has started
    protected void primeFlywheel() {
        mechanisms.spinUpFlywheel(nextShotRPM());
    }

    protected double nextShotRPM() {
        switch (pathState) {
            case RETURN_TO_SHOOT1:
            case SHOOT_RETURN:
                return getFirstShotRPM();
            case CROSS_TO_OTHER_SPOT:
            case SHOOT_CROSS:
                return crossRPM();
            case EXTRA_APPROACH:
            case EXTRA_INTAKE:
            case EXTRA_PICKUP:
                return afterExtraPickup() == PathState.RETURN_TO_SHOOT1 ? getFirstShotRPM() : getShot3RPM();
            case SHOOT_PRELOAD2:
                // Called once volley 2 is done, so this is for volley 3
            case PRE_SHOOT_POS2_SHOOT_POS2:
            case INTAKE2:
            case FLOWER3_PICKUP:
            case FLOWER3_TO_SHOOT:
            case SHOOT_PRELOAD3:
            case SHOOT_POS2_PARK_POS:
            case DONE:
            case BACK_TO_LOWER:
            case BACK_LOWER_WAIT:
            case BACK_TO_PICKUP:
                return getShot3RPM();
            default:
                return getShot2RPM();
        }
    }

    // RPM for the volley shot in this state, plus the change from a Limelight correction
    protected double volleyRPM(PathState shot) {
        return plannedVolleyRPM(shot) + rpmCorrection;
    }

    protected double plannedVolleyRPM(PathState shot) {
        switch (shot) {
            case SHOOT_PRELOAD1:
            case SHOOT_RETURN:
                return getFirstShotRPM();
            case SHOOT_PRELOAD2:
            case SHOOT_WALL:
                return getShot2RPM();
            case SHOOT_CROSS:
                return crossRPM();
            default:
                return getShot3RPM();
        }
    }

    // First volley spin up, timed from auto start so it keeps going through the MOVE path
    protected boolean firstSpinUpDone() {
        double rpm = getFirstShotRPM() + rpmCorrection;
        mechanisms.spinUpFlywheel(rpm);
        mechanisms.intakeKeepFlywheel();
        double t = opModeTimer.seconds();
        boolean settled = updateAtSpeed(rpm, t) >= SPIN_UP_SETTLE_TIME;
        return (settled && t >= MIN_SPIN_UP_TIME) || t >= SPIN_UP_TIME;
    }

    // Seconds the flywheel has been within RPM_TOLERANCE of the target, -1 if it isn't now. Call every loop
    private double updateAtSpeed(double targetRPM, double t) {
        boolean atSpeed = !mechanisms.isFlywheelRamping()
                && Math.abs(mechanisms.getFlywheelRPM() - targetRPM) <= RPM_TOLERANCE;
        if (!atSpeed) {
            atSpeedSince = -1;
            return -1;
        }
        if (atSpeedSince < 0) {
            atSpeedSince = t;
        }
        return t - atSpeedSince;
    }

    // True if the CELL on the robot's side was just read up (not moving or down), or there is no Limelight to tell
    protected boolean hiveUpHere() {
        if (hive == null) {
            return true;
        }
        double y = follower.pose().y();
        return hive.isUp(y) && hive.secondsSinceSeen(y) <= HIVE_SEEN_MAX_AGE;
    }

    // Reads the robot pose from the Limelight while it stands at the shoot pose, corrects the follower with it and
    // turns to the corrected aim. True once the robot is ready to feed: corrected, gave up, or not used here
    private boolean relocalizeForShot(double t) {
        if (relocalizeStage == RelocalizeStage.DONE) {
            return true;
        }
        if (relocalizeStage == RelocalizeStage.REAIMING) {
            double error = turnSize(follower.pose().heading(), reaimHeading);
            if (error <= Math.toRadians(REAIM_TOLERANCE_DEG) || t - reaimStartTime >= REAIM_TIMEOUT) {
                Log.i("Relocalize", String.format(Locale.US, "%s re-aimed in %.2fs, %.1f deg off",
                        pathState, t - reaimStartTime, Math.toDegrees(error)));
                relocalizeStage = RelocalizeStage.DONE;
                return true;
            }
            return false;
        }
        if (hive == null || !RELOCALIZE_BEFORE_SHOT || !relocalizeBefore(pathState)) {
            relocalizeStage = RelocalizeStage.DONE;
            return true;
        }
        if (relocalizeStartTime < 0) {
            relocalizeStartTime = t;
            relocalizeCount = 0;
            relocalizeEmptyFrames = 0;
            hive.setTrackPose(true);
            return false;
        }
        if (hive.takePoseFrame()) {
            Pose seen = hive.getFramePose();
            Pose p = follower.pose();
            boolean still = follower.velocity().linSpeed() <= RELOCALIZE_MAX_SPEED
                    && Math.abs(follower.velocity().omega) <= Math.toRadians(RELOCALIZE_MAX_TURN_DEG);
            if (seen == null) {
                relocalizeEmptyFrames++;
            } else if (still && relocalizeCount < RELOCALIZE_SAMPLES) {
                // How far the Limelight says the follower pose is off
                relocalizeDx[relocalizeCount] = seen.x() - p.x();
                relocalizeDy[relocalizeCount] = seen.y() - p.y();
                relocalizeDh[relocalizeCount] = Math.IEEEremainder(seen.heading() - p.heading(), 2 * Math.PI);
                relocalizeCount++;
            }
        }
        if (relocalizeCount >= RELOCALIZE_SAMPLES) {
            applyRelocalize(t);
            return relocalizeStage == RelocalizeStage.DONE;
        }
        boolean noTags = relocalizeCount == 0 && relocalizeEmptyFrames >= RELOCALIZE_GIVE_UP_FRAMES;
        if (noTags || t - relocalizeStartTime >= RELOCALIZE_MAX_TIME) {
            finishRelocalize(String.format(Locale.US, "gave up after %.2fs, %d good frames, %d without tags",
                    t - relocalizeStartTime, relocalizeCount, relocalizeEmptyFrames));
            return true;
        }
        return false;
    }

    private void applyRelocalize(double t) {
        double dx = 0, dy = 0, sumCos = 0, sumSin = 0;
        for (int i = 0; i < relocalizeCount; i++) {
            dx += relocalizeDx[i];
            dy += relocalizeDy[i];
            sumCos += Math.cos(relocalizeDh[i]);
            sumSin += Math.sin(relocalizeDh[i]);
        }
        dx /= relocalizeCount;
        dy /= relocalizeCount;
        double dh = Math.atan2(sumSin, sumCos);
        for (int i = 0; i < relocalizeCount; i++) {
            boolean spread = Math.hypot(relocalizeDx[i] - dx, relocalizeDy[i] - dy) > RELOCALIZE_MAX_SPREAD
                    || turnSize(relocalizeDh[i], dh) > Math.toRadians(RELOCALIZE_MAX_HEADING_SPREAD_DEG);
            if (spread) {
                finishRelocalize("frames don't agree, not corrected");
                return;
            }
        }
        if (Math.hypot(dx, dy) > RELOCALIZE_MAX_JUMP || Math.abs(dh) > Math.toRadians(RELOCALIZE_MAX_HEADING_JUMP_DEG)) {
            finishRelocalize(String.format(Locale.US, "correction too big (%.1f in, %.1f deg), not corrected",
                    Math.hypot(dx, dy), Math.toDegrees(dh)));
            return;
        }
        if (!RELOCALIZE_HEADING) {
            dh = 0;
        }
        Pose p = follower.pose();
        Pose corrected = new Pose(p.x() + dx, p.y() + dy, Angle.normalize(p.heading() + dh));
        follower.setPose(corrected);

        // Keep the hand tuned heading and RPM of the planned pose, only add the change the aim math gives for
        // shooting from the corrected spot instead
        boolean red = isRed();
        Pose plannedAim = aimedPose(here.x(), here.y(), red);
        Pose correctedAim = aimedPose(corrected.x(), corrected.y(), red);
        double headingChange = Math.IEEEremainder(correctedAim.heading() - plannedAim.heading(), 2 * Math.PI);
        reaimHeading = Angle.normalize(here.heading() + headingChange);
        volleyHeading = reaimHeading;
        double rpmChange = aimedRPM(correctedAim, red) - aimedRPM(plannedAim, red);
        rpmCorrection = Math.max(-RELOCALIZE_MAX_RPM_CHANGE, Math.min(RELOCALIZE_MAX_RPM_CHANGE, rpmChange));

        // Hold where the robot is: holding the planned pose would drive it there, which can be into the wall
        follower.hold(new Pose(corrected.x(), corrected.y(), reaimHeading));
        reaimStartTime = t;
        finishRelocalize(String.format(Locale.US,
                "moved %.1f, %.1f in, %.1f deg, aim %+.1f deg, rpm %+.1f",
                dx, dy, Math.toDegrees(dh), Math.toDegrees(headingChange), rpmCorrection));
        relocalizeStage = RelocalizeStage.REAIMING;
    }

    private void finishRelocalize(String why) {
        Log.i("Relocalize", pathState + " " + why);
        hive.setTrackPose(false);
        relocalizeStage = RelocalizeStage.DONE;
    }

    // Returns true when the volley is done, the flywheel keeps spinning for the next volley
    protected boolean runShoot(double feedTime) {
        double t = pathTimer.seconds();
        if (feedStartTime < 0) {
            // Runs alongside the spin up, the RPM it changes is used right away
            boolean placed = relocalizeForShot(t);
            boolean ready;
            if (pathState == PathState.SHOOT_PRELOAD1) {
                ready = firstSpinUpDone();
            } else {
                // Flywheel is usually already at speed for the later volleys, this only waits if it isn't
                mechanisms.spinUpFlywheel(volleyRPM(pathState));
                ready = !WAIT_FOR_RPM_LATER_VOLLEYS
                        || updateAtSpeed(volleyRPM(pathState), opModeTimer.seconds()) >= 0 || t >= MAX_RPM_WAIT;
            }
            // Not placed yet, or a CELL that is down or moving
            if (!placed || (waitForUpBefore(pathState) && (t < getReturnSettleTime() || !hiveUpHere()))) {
                return false;
            }
            if (USE_SHOOT_CHECK) {
                // Teleop's check decides, the old timing only feeds after it has waited SHOOT_CHECK_MAX_WAIT
                if (!ready) {
                    oldReadySince = -1;
                } else if (oldReadySince < 0) {
                    oldReadySince = t;
                }
                boolean checkReady = isShootCheckReady();
                if (!checkReady && ready && t - oldReadySince >= SHOOT_CHECK_MAX_WAIT) {
                    giveUpShootCheck("before the first ball");
                }
                ready = checkReady || checkGivenUp;
            }
            if (!ready) {
                return false;
            }
            feedStartTime = t;
            lastShootTime = t;
            fedTime = 0;
            checkWaitSince = -1;
            if (countingThrough) {
                // Balls already shot on the drive here count for this volley
                countingThrough = false;
            } else {
                shotCounter.reset();
                lastLoggedShots = 0;
            }
            jiggleStartTime = -1;
            movedForward = false;
            Log.i("ThreeCycleAutoBase", String.format(Locale.US, "%s feeding at %.1f rpm at %.2fs, %d balls already%s%s",
                    pathState, mechanisms.getFlywheelRPM(), opModeTimer.seconds(), shotCounter.getShots(),
                    mechanisms.isFlywheelRamping() ? " (still ramping)" : "", shootCheckText()));
        }
        // Pauses the feed while the check doesn't pass (the RPM dip after a ball), not while jiggling
        boolean feed = true;
        if (USE_SHOOT_CHECK && !checkGivenUp && jiggleStartTime < 0) {
            if (isShootCheckReady()) {
                checkWaitSince = -1;
            } else {
                if (checkWaitSince < 0) {
                    checkWaitSince = t;
                }
                if (t - checkWaitSince >= SHOOT_CHECK_MAX_WAIT) {
                    giveUpShootCheck("between balls");
                } else {
                    feed = false;
                }
            }
        }
        // Transfer off during the two jiggle moves, back on once it is back where it shot from (the wait)
        boolean jiggleMoving = jiggleStartTime >= 0 && jiggleMove < 2;
        if (jiggleMoving) {
            mechanisms.stopTransferKeepIntake();
        } else if (feed) {
            mechanisms.shoot();
            fedTime += t - lastShootTime;
        } else {
            mechanisms.pauseFeed();
        }
        lastShootTime = t;
        double rpm = mechanisms.getFlywheelRPM();
        double target = volleyRPM(pathState);
        shotCounter.update(rpm, target, t, !mechanisms.isFlywheelRamping());
        int shots = shotCounter.getShots();
        if (shots > lastLoggedShots) {
            // One line per detected ball, easy to find in the match log
            Log.i("ShotDetected", String.format(Locale.US, "%s ball %d at %.2fs, rpm %.0f target %.0f",
                    pathState, shots, opModeTimer.seconds(), rpm, target));
        }
        lastLoggedShots = shots;
        // Logged every loop while feeding, so built without String.format
        StringBuilder line = shotLogLine;
        line.setLength(0);
        line.append(pathState).append(" t=");
        appendFixed(line, t - feedStartTime, 1000);
        line.append(" rpm=");
        appendFixed(line, rpm, 10);
        line.append(" target=");
        appendFixed(line, target, 10);
        line.append(" shots=").append(shots);
        if (jiggleStartTime >= 0) line.append(" jiggle");
        if (!feed) line.append(" paused");
        if (jiggleMoving) line.append(" transfer off");
        if (Double.isFinite(shootCheck.simGap)) {
            line.append(" gap=");
            appendFixed(line, shootCheck.simGap, 10);
            line.append(" needs=");
            appendFixed(line, shootCheck.neededGap, 10);
        }
        Log.i("ShotRPM", line.toString());

        if (shots >= BALLS_PER_VOLLEY) {
            return endVolley("all " + shots + " balls counted");
        }
        // Only time spent feeding counts, not the check's pauses
        if (fedTime < feedTime) {
            return false;
        }
        // No jiggle when feeding through, the drive away shakes the balls anyway
        if (!JIGGLE_ENABLED || feedsThrough()) {
            return endVolley("feed time up with " + shots + " balls counted");
        }
        if (jiggleStartTime < 0) {
            // Feed time is up and a ball may be stuck, shake it loose
            startJiggle(t, shots);
            Log.i("ThreeCycleAutoBase", pathState + " jiggling with " + shots + " balls counted");
            return false;
        }
        if (shots > jiggleShots) {
            return endVolley("ball counted while jiggling, " + shots + " total");
        }
        if (jiggleMove < 2) {
            if (runJiggleMoves(t)) {
                jiggleWaitStart = t;
            }
            return false;
        }
        if (t >= jiggleWaitStart + JIGGLE_WAIT_TIME) {
            return endVolley("jiggle wait up with " + shots + " balls counted");
        }
        return false;
    }

    // Teleop's auto shoot check on the robot as it is now, at this volley's RPM and aim
    private boolean isShootCheckReady() {
        Pose p = follower.pose();
        boolean red = isRed();
        // The model's best shot from here, only its gap is used: the RPM and heading stay the hand tuned ones
        ShotCalculator.Shot best = ShotCalculator.solve(p.x(), p.y(), p.heading(), velX, velY, accelX, accelY,
                turnRate, red);
        double aim = Double.isNaN(volleyHeading) ? here.heading() : volleyHeading;
        double headingError = Math.IEEEremainder(aim - p.heading(), 2 * Math.PI);
        return shootCheck.isReady(best, true, p.x(), p.y(), p.heading(), velX, velY, accelX, accelY, turnRate, red,
                mechanisms.getFlywheelRPM(), volleyRPM(pathState), mechanisms.isFlywheelRamping(), headingError);
    }

    // Feeds the rest of this volley without the check
    private void giveUpShootCheck(String when) {
        checkGivenUp = true;
        Log.i("ThreeCycleAutoBase", String.format(Locale.US,
                "%s shoot check not passing %s after %.2fs, feeding anyway%s", pathState, when, SHOOT_CHECK_MAX_WAIT, shootCheckText()));
    }

    // The check's last gap for the log
    private String shootCheckText() {
        if (!USE_SHOOT_CHECK) {
            return "";
        }
        if (shootCheck.noShotBlocked) {
            return ", check: model finds no shot here";
        }
        if (!Double.isFinite(shootCheck.simGap)) {
            return ", check: no simulation";
        }
        return String.format(Locale.US, ", check: gap %.1f in, needs %.1f, release rpm %.0f",
                shootCheck.simGap, shootCheck.neededGap, shootCheck.releaseRPM);
    }

    // Follower speed smoothed like teleop, plus a smoothed acceleration, for the shoot check
    private void updateVelocity() {
        double now = opModeTimer.seconds();
        double dt = lastVelocityTime < 0 ? 0 : now - lastVelocityTime;
        lastVelocityTime = now;
        Velocity v = follower.velocity();
        double velocityBlend = blend(dt, VELOCITY_SMOOTHING_TIME);
        double accelBlend = blend(dt, ACCELERATION_SMOOTHING_TIME);
        double newVelX = velX + velocityBlend * (v.vx - velX);
        double newVelY = velY + velocityBlend * (v.vy - velY);
        if (dt > 1e-3) {
            accelX += accelBlend * ((newVelX - velX) / dt - accelX);
            accelY += accelBlend * ((newVelY - velY) / dt - accelY);
        }
        turnRate += velocityBlend * (v.omega - turnRate);
        velX = newVelX;
        velY = newVelY;
    }

    // 0 to 1, how much of a new reading to blend in after dt for this smoothing time
    private static double blend(double dt, double smoothingTime) {
        return smoothingTime <= 0 ? 1 : 1 - Math.exp(-Math.max(0, dt) / smoothingTime);
    }

    // Appends v rounded to 1 / scale (scale 10 = one decimal), like %.1f
    private static void appendFixed(StringBuilder sb, double v, long scale) {
        long r = Math.round(Math.abs(v) * scale);
        if (v < 0 && r != 0) sb.append('-');
        sb.append(r / scale);
        sb.append('.');
        long frac = r % scale;
        for (long d = scale / 10; d > 0; d /= 10) {
            sb.append((char) ('0' + frac / d % 10));
        }
    }

    private boolean endVolley(String why) {
        volleysDone++;
        preloaded = false;
        Log.i("ThreeCycleAutoBase", String.format(Locale.US, "%s done after %.2fs: %s",
                pathState, pathTimer.seconds() - feedStartTime, why));
        primeFlywheel();
        if (feedsThrough()) {
            // Transfer stays on and the intake goes to full for the flower pickup
            feedingThrough = true;
            countingThrough = true;
            shotCounter.reset();
            lastLoggedShots = 0;
            mechanisms.intakeAndShoot();
        } else {
            mechanisms.intakeKeepFlywheel();
            // Shot out, the drive to the next flower spins the transfer (travelEmpty)
            empty = true;
        }
        return true;
    }

    // Counts balls shot on the drive from volley 2 into volley 3 (the transfer keeps feeding), for volley 3
    private void countThrough() {
        shotCounter.update(mechanisms.getFlywheelRPM(), volleyRPM(PathState.SHOOT_PRELOAD3), pathTimer.seconds(),
                !mechanisms.isFlywheelRamping());
        int shots = shotCounter.getShots();
        if (shots > lastLoggedShots) {
            Log.i("ShotDetected", String.format(Locale.US, "%s ball %d at %.2fs (feeding through, for volley 3)",
                    pathState, shots, opModeTimer.seconds()));
        }
        lastLoggedShots = shots;
    }

    // Volley 2 of the three cycle keeps feeding into volley 3
    private boolean feedsThrough() {
        return FEED_THROUGH_2_TO_3 && pathState == PathState.SHOOT_PRELOAD2;
    }

    // Driving to a flower with no balls: transfer on so a ball picked up on the way goes through, off near the flower
    private void travelEmpty(Pose flower) {
        Pose p = follower.pose();
        if (empty && Math.hypot(p.x() - flower.x(), p.y() - flower.y()) > EMPTY_TRANSFER_STOP_DISTANCE) {
            mechanisms.intakeAndShoot();
        } else {
            mechanisms.intakeKeepFlywheel();
        }
    }

    // Starts the intake tail of the drive away from a flower, garden = GARDEN_INTAKE_TAIL_TIME
    private void startIntakeTail(boolean garden) {
        intakeTailStart = opModeTimer.seconds();
        gardenTail = garden;
        tailPreload = true;
    }

    // Leaving a flower the intake runs INTAKE_TAIL_TIME into the drive away, the transfer its last TRANSFER_TAIL_TIME.
    // From the garden: GARDEN_INTAKE_TAIL_TIME, preload ending at GARDEN_PRELOAD_END, then the intake off
    private void runIntakeTail() {
        if (intakeTailStart < 0 || pathState == PathState.DONE) {
            return;
        }
        double tail = opModeTimer.seconds() - intakeTailStart;
        double end = gardenTail ? GARDEN_INTAKE_TAIL_TIME : INTAKE_TAIL_TIME;
        double preloadEnd = gardenTail ? GARDEN_PRELOAD_END : INTAKE_TAIL_TIME;
        if (tail >= end) {
            intakeTailStart = -1;
            if (gardenTail) {
                gardenTail = false;
                intakeOffForDrive = true;
                mechanisms.resetFeeder();
                mechanisms.stopIntake();
            } else {
                endFlowerIntake();
            }
        } else if (tailPreload && tail >= preloadEnd - TRANSFER_TAIL_TIME && tail < preloadEnd && !preloaded) {
            mechanisms.intakeAndShoot();
        } else {
            mechanisms.intakeKeepFlywheel();
        }
    }

    // One shake at a flower as soon as the state starts. True once done
    private boolean shakeAtFlower() {
        double t = pathTimer.seconds();
        if (!pathStarted) {
            pathStarted = true;
            flowerShakeDone = -1;
            pressingFlower = true;
            pressSlowSince = -1;
            pressStartPose = follower.pose();
            return false;
        }
        if (pressingFlower) {
            if (!pressIntoFlower(t)) {
                return false;
            }
            pressingFlower = false;
            // Shakes from where it touched, centered a little past it so the hold keeps pushing in
            movedForward = true;
            startJiggle(t, 0);
            jiggleForward = FLOWER_HOLD_IN;
            startJiggleMove(t);
            return false;
        }
        if (jiggleMove < 2 && !runJiggleMoves(t)) {
            return false;
        }
        if (flowerShakeDone < 0) {
            flowerShakeDone = t;
        }
        return true;
    }

    // Drives on forward (along the flower pose's heading) until the pods show it stopped: touching. True once done
    private boolean pressIntoFlower(double t) {
        Pose p = follower.pose();
        double heading = here.heading();
        double c = Math.cos(heading), s = Math.sin(heading);
        Velocity v = follower.velocity();
        double forwardSpeed = v.vx * c + v.vy * s;
        if (t > FLOWER_CONTACT_TIME && forwardSpeed < FLOWER_CONTACT_SPEED) {
            if (pressSlowSince < 0) pressSlowSince = t;
        } else {
            pressSlowSince = -1;
        }
        boolean contact = pressSlowSince >= 0 && t - pressSlowSince >= FLOWER_CONTACT_TIME;
        double traveled = (p.x() - pressStartPose.x()) * c + (p.y() - pressStartPose.y()) * s;
        if (contact || t > FLOWER_PRESS_TIMEOUT || traveled > FLOWER_PRESS_MAX_TRAVEL) {
            double past = (p.x() - here.x()) * c + (p.y() - here.y()) * s;
            Log.i("FlowerPress", String.format(Locale.US, "%s %s after %.2f s, %.2f in past the pose (pressed %.2f in)",
                    pathState, contact ? "touched" : traveled > FLOWER_PRESS_MAX_TRAVEL ? "went too far" : "timed out",
                    t, past, traveled));
            return true;
        }
        // Robot frame: forward, strafe left to stay on the pose's line, counterclockwise turn to its heading
        double left = -(p.x() - here.x()) * s + (p.y() - here.y()) * c;
        double strafe = Math.max(-0.2, Math.min(0.2, -left * 0.15));
        double turn = Math.max(-0.3, Math.min(0.3, 2.0 * Math.IEEEremainder(heading - p.heading(), 2 * Math.PI)));
        follower.manual(FLOWER_PRESS_POWER, strafe, turn);
        return false;
    }

    // Starts a shake from where the robot is, the first of the volley also moves SHAKE_FORWARD
    private void startJiggle(double t, int shots) {
        jiggleStartTime = t;
        jiggleShots = shots;
        jiggleMove = 0;
        jiggleCenter = follower.pose();
        jiggleForward = movedForward ? 0 : SHAKE_FORWARD;
        movedForward = true;
        startJiggleMove(t);
    }

    // Steps the two shake moves, true once both are done
    private boolean runJiggleMoves(double t) {
        if ((t - jiggleMoveTime > MIN_PATH_TIME && !follower.isBusy()) || t - jiggleMoveTime > JIGGLE_MOVE_TIMEOUT) {
            jiggleMove++;
            if (jiggleMove < 2) {
                startJiggleMove(t);
            } else {
                return true;
            }
        }
        return false;
    }

    // Move 0 goes JIGGLE_DISTANCE to the robot's right and jiggleForward forward, move 1 back left (still forward)
    private void startJiggleMove(double t) {
        double offset = jiggleMove == 0 ? JIGGLE_DISTANCE : 0;
        double heading = jiggleCenter.heading();
        // Robot right is the heading turned 90 deg clockwise, forward (intake end) is the heading
        Pose target = new Pose(
                jiggleCenter.x() + Math.sin(heading) * offset + Math.cos(heading) * jiggleForward,
                jiggleCenter.y() - Math.cos(heading) * offset + Math.sin(heading) * jiggleForward,
                heading);
        Pose p = follower.pose();
        follower.follow(line(new Pose(p.x(), p.y(), heading), target).constant(heading));
        jiggleMoveTime = t;
    }

    // ---------------- States ----------------

    // Other autos handle their own states here
    protected void handleExtraState() {
    }

    public void statePathUpdate() {
        // Running late, go park. Not while going around the HIVE, it was only started with time to get there
        if (opModeTimer.seconds() > getParkDeadline()
                && pathState != PathState.CROSS_TO_OTHER_SPOT
                && pathState != PathState.SHOOT_POS2_PARK_POS
                && pathState != PathState.DONE) {
            Log.w("ThreeCycleAutoBase", String.format(Locale.US, "past park deadline %.1fs, going to park",
                    getParkDeadline()));
            if (isPickupSpot(pathState)) {
                mechanisms.intakeKeepFlywheel();
            } else {
                mechanisms.resetFeeder();
                mechanisms.stopIntake();
            }
            // Cut off at a flower: keep intaking on the way out, flower down, then preload (PARK_INTAKE_TIME)
            parkIntakeStart = isAtFlower(pathState) ? opModeTimer.seconds() : -1;
            intakeUntilParked = pathState == PathState.EXTRA_INTAKE || pathState == PathState.EXTRA_PICKUP;
            if (parkIntakeStart >= 0) {
                intakeTailStart = -1;
                gardenTail = false;
                flowerRaisePending = false;
            }
            setPathState(PathState.SHOOT_POS2_PARK_POS);
        }

        switch (pathState) {
            case WAIT_FOR_TIP:
                // Spin up while waiting for our CELL on this side to tip up
                firstSpinUpDone();
                if (hiveUpHere()) {
                    Log.i("ThreeCycleAutoBase", String.format(Locale.US, "HIVE tipped at %.2fs", opModeTimer.seconds()));
                    setPathState(PathState.MOVE);
                }
                break;

            case MOVE:
                firstSpinUpDone();
                if (!pathStarted) {
                    checkStartPose("first path");
                }
                // From the start pose itself, not the Pinpoint: one stale read sent this path into the wall
                if (runPathTo(() -> withHeading(line(getStartPose(), getFirstShotPose()), getStartPose(),
                                getFirstShotPose()), getFirstShotPose(),
                        SHOOT1_TO_SHOOT1_1_TIMEOUT)) {
                    setPathState(PathState.SHOOT_PRELOAD1);
                }
                break;

            case SHOOT_PRELOAD1:
                if (runShoot(FEED_TIME_1)) {
                    setPathState(afterFirstVolley());
                }
                break;

            case SHOOT_POS1_SHOOT_POS_1_1:
                travelEmpty(getIntakePose());
                if (runPathTo(() -> lineTo(getFirstShotPose(), getShootPose1_1()), getShootPose1_1(),
                        SHOOT1_TO_SHOOT1_1_TIMEOUT)) {
                    setPathState(PathState.SHOOT_POS1_1_INTAKE_POS);
                }
                break;

            case SHOOT_POS1_1_INTAKE_POS:
                travelEmpty(getIntakePose());
                if (runPathTo(this::buildIntakePath, getIntakePose(), SHOOT1_1_TO_INTAKE_TIMEOUT)) {
                    setPathState(PathState.INTAKE1);
                }
                break;

            case INTAKE1:
                empty = false;
                mechanisms.intakeKeepFlywheel();
                if (pathTimer.seconds() >= getGardenIntakeTime()) {
                    // Raised once the drive away has started, the intake keeps going into it
                    flowerRaisePending = true;
                    flowerRaiseDelay = FLOWER_RAISE_DELAY;
                    startIntakeTail(true);
                    setPathState(afterGardenIntake());
                }
                break;

            case INTAKE_POS_SHOOT_POS2:
                if (intakeTailStart < 0 && pathTimer.seconds() > 0.5) {
                    stopIntakeIfDone();
                }
                primeFlywheel();
                // As late as it can and still be down FLOWER_WALL_CLEARANCE from the wall
                if (shoot2WallDistance() <= shoot2LowerWallDistance()) {
                    mechanisms.lowerFlower();
                }
                // The spot is close to the wall, a stall there counts as there
                if (runPathTo(this::buildShoot2Path, getPreShootPose2(), INTAKE_TO_SHOOT2_TIMEOUT)
                        || stoppedAtWall(getPreShootPose2())) {
                    here = getPreShootPose2();
                    mechanisms.lowerFlower();
                    setPathState(PathState.SHOOT_PRELOAD2);
                }
                break;

            case BACK_TO_LOWER:
                // Out from the wall first, the flower can't lower at the first shoot pose
                travelEmpty(getPreShootPose2());
                primeFlywheel();
                if (runPathTo(() -> lineTo(here, getBackLowerPose()), getBackLowerPose(), BACK_TO_LOWER_TIMEOUT)) {
                    mechanisms.lowerFlower();
                    setPathState(PathState.BACK_LOWER_WAIT);
                }
                break;

            case BACK_LOWER_WAIT:
                travelEmpty(getPreShootPose2());
                primeFlywheel();
                if (pathTimer.seconds() >= FLOWER_LOWER_TIME) {
                    setPathState(PathState.BACK_TO_PICKUP);
                }
                break;

            case BACK_TO_PICKUP:
                // From the lower pose to in front of the flower, then INTAKE2 drives in
                travelEmpty(getFlowerPose());
                primeFlywheel();
                if (runPathTo(() -> lineTo(here, getFlowerApproachPose()), getFlowerApproachPose(),
                        BACK_TO_PICKUP_TIMEOUT)) {
                    mechanisms.lowerFlower();
                    setPathState(PathState.INTAKE2);
                }
                break;

            case SHOOT_PRELOAD2:
                if (runShoot(FEED_TIME_2)) {
                    setPathState(PathState.PRE_SHOOT_POS2_SHOOT_POS2);
                }
                break;

            case PRE_SHOOT_POS2_SHOOT_POS2:
                // Turn square to the wall in front of the flower
                empty = false;
                mechanisms.intakeKeepFlywheel();
                if (runPathTo(() -> lineTo(getPreShootPose2(), getFlowerApproachPose()), getFlowerApproachPose(),
                        PRE_SHOOT2_TO_SHOOT2_TIMEOUT)) {
                    setPathState(PathState.INTAKE2);
                }
                break;

            case INTAKE2:
                // Straight into the flower, a stall there counts as there
                empty = false;
                mechanisms.intakeKeepFlywheel();
                if (runPathTo(() -> lineTo(getFlowerApproachPose(), getFlowerPose()), getFlowerPose(),
                        FLOWER3_INTAKE_TIMEOUT) || stoppedAtWall(getFlowerPose())) {
                    here = getFlowerPose();
                    setPathState(PathState.FLOWER3_PICKUP);
                }
                break;

            case FLOWER3_PICKUP:
                mechanisms.intakeKeepFlywheel();
                if (shakeAtFlower() && pathTimer.seconds() >= getFlower3PickupTime()) {
                    setPathState(PathState.FLOWER3_TO_SHOOT);
                }
                break;

            case FLOWER3_TO_SHOOT:
                mechanisms.intakeKeepFlywheel();
                primeFlywheel();
                // here stays pre-shoot pose 2 so the paths after volley 3 are picked the same as before
                if (runPathTo(() -> lineTo(here, getShootPose3()), getPreShootPose2(), FLOWER3_TO_SHOOT_TIMEOUT)) {
                    setPathState(PathState.SHOOT_PRELOAD3);
                }
                break;

            case SHOOT_PRELOAD3:
                if (runShoot(FEED_TIME_3)) {
                    setPathState(afterThirdVolley());
                }
                break;

            case RETURN_TO_SHOOT1:
                if (intakeTailStart < 0 && pathTimer.seconds() > 0.5) {
                    stopIntakeIfDone();
                }
                primeFlywheel();
                if (runPathTo(this::buildReturnPath, getFirstShotPose(),
                        RETURN_TO_SHOOT1_TIMEOUT)) {
                    if (hive != null && assumeDownIfUnseen()) {
                        hive.check();
                        double y = follower.pose().y();
                        if (hive.secondsSinceSeen(y) > HIVE_SEEN_MAX_AGE) {
                            hive.assumeDown(y);
                        }
                    }
                    if (stopIntakeAtReturn() && isSecondVolley()) {
                        mechanisms.resetFeeder();
                        mechanisms.stopIntake();
                    }
                    setPathState(PathState.SHOOT_RETURN);
                }
                break;

            case SHOOT_RETURN:
                if (feedStartTime < 0 && hasTippedHere()) {
                    Log.i("ThreeCycleAutoBase", "first shoot CELL tipped after all, going around to pre-shoot pose 2");
                    setPathState(PathState.TIPPED_TO_SHOOT2);
                    break;
                }
                // ExtraLoad: shoots only once our CELL is seen up, otherwise around to pre-shoot pose 2
                if (feedStartTime < 0 && crossIfNotUp() && waitOrCross(getPreShootPose2(), FEED_TIME_2, false)) {
                    break;
                }
                if (runShoot(FEED_TIME_RETURN)) {
                    setPathState(afterReturnShot());
                }
                break;

            case CROSS_TO_OTHER_SPOT:
                mechanisms.raiseFlower();
                if (intakeTailStart < 0) {
                    stopIntakeIfDone();
                }
                mechanisms.spinUpFlywheel(crossRPM());
                if (runPathTo(() -> crossPath, crossTarget, CROSS_TIMEOUT) || stoppedAtWall(crossTarget)) {
                    here = crossTarget;
                    setPathState(PathState.SHOOT_CROSS);
                }
                break;

            case SHOOT_CROSS:
                // From the park wall: like ExtraLoad's return volley, not seen up = around to pre-shoot pose 2
                // Tip already seen at the wall (getWallTipWaitTime): shoots without checking our CELL here
                if (feedStartTime < 0 && crossFromWall && getWallTipWaitTime() <= 0
                        && waitOrCross(getPreShootPose2(), FEED_TIME_2, false)) {
                    break;
                }
                // Otherwise waits for our CELL up here (waitForUpBefore), no going back
                if (runShoot(samePlace(here, getFirstShotPose()) ? FEED_TIME_RETURN : FEED_TIME_2)) {
                    setPathState(extraOrPark());
                }
                break;

            case TIPPED_TO_SHOOT2:
                // Same as INTAKE_POS_SHOOT_POS2, only the path is different
                if (intakeTailStart < 0 && pathTimer.seconds() > 0.5) {
                    stopIntakeIfDone();
                }
                primeFlywheel();
                if (pathTimer.seconds() > 2.5) {
                    mechanisms.lowerFlower();
                }
                if (runPathTo(this::buildTippedShoot2Path, getPreShootPose2(), TIPPED_TO_SHOOT2_TIMEOUT)
                        || stoppedAtWall(getPreShootPose2())) {
                    here = getPreShootPose2();
                    mechanisms.lowerFlower();
                    setPathState(PathState.SHOOT_PRELOAD2);
                }
                break;

            case EXTRA_APPROACH:
                // Like runExtraIntake, but the transfer spins on the way
                if (afterExtraPickup() == PathState.SHOOT_POS2_PARK_POS) {
                    parkFlywheel();
                } else {
                    primeFlywheel();
                }
                if (intakeOffAfterLastVolley()) {
                    // Turned back on at the flower (EXTRA_INTAKE)
                    mechanisms.resetFeeder();
                    mechanisms.stopIntake();
                } else {
                    travelEmpty(getExtraIntakeEndPose());
                }
                if (pathTimer.seconds() > getExtraLowerDelay()) {
                    mechanisms.lowerFlower();
                }
                if (runPathTo(this::buildExtraApproachPath, getExtraApproachPose(),
                        EXTRA_APPROACH_TIMEOUT)) {
                    mechanisms.lowerFlower();
                    setPathState(PathState.EXTRA_INTAKE);
                }
                break;

            case EXTRA_INTAKE:
                empty = false;
                runExtraIntake(false);
                if (runPathTo(() -> lineTo(getExtraApproachPose(), getExtraIntakeEndPose()),
                        getExtraIntakeEndPose(), EXTRA_INTAKE_TIMEOUT) || stoppedAtWall(getExtraIntakeEndPose())) {
                    here = getExtraIntakeEndPose();
                    setPathState(PathState.EXTRA_PICKUP);
                }
                break;

            case EXTRA_PICKUP: {
                boolean shaken = shakeAtFlower();
                // Preload right after the shake
                boolean preload = flowerShakeDone >= 0 && pathTimer.seconds() - flowerShakeDone < TRANSFER_TAIL_TIME;
                preloaded |= preload;
                runExtraIntake(preload);
                if (shaken && (pathTimer.seconds() >= getExtraPickupTime()
                        || pathTimer.seconds() - flowerShakeDone >= getExtraAfterShakeTime())) {
                    extraDone = true;
                    startIntakeTail(false);
                    PathState next = afterExtraPickup();
                    if (next == PathState.RETURN_TO_SHOOT1 && returnOnlyIfTime() && !hasTimeForReturn()) {
                        Log.i("ThreeCycleAutoBase", "no time to go back and shoot, parking from the extra flower");
                        next = PathState.SHOOT_POS2_PARK_POS;
                    }
                    intakeUntilParked = next == PathState.SHOOT_POS2_PARK_POS;
                    // Back to shoot: raised on the drive away, not after volley 4 (park raises it itself)
                    if (!intakeUntilParked) {
                        flowerRaisePending = true;
                        flowerRaiseDelay = FLOWER_RAISE_DELAY + EXTRA_FLOWER_RAISE_EXTRA;
                    }
                    setPathState(next);
                }
                break;
            }

            case WALL_APPROACH:
                // Flower up once the robot has pulled away from the flower
                if (pathTimer.seconds() >= VOLLEY3_FLOWER_RAISE_DELAY) {
                    mechanisms.raiseFlower();
                }
                primeFlywheel();
                travelEmpty(getWallPose());
                if (runPathTo(() -> lineTo(here, getWallApproachPose()), getWallApproachPose(), WALL_APPROACH_TIMEOUT)) {
                    setPathState(PathState.WALL_INTAKE);
                }
                break;

            case WALL_INTAKE:
                // Intake first into the wall, a stall there counts as there
                empty = false;
                mechanisms.intakeKeepFlywheel();
                primeFlywheel();
                if (runPathTo(() -> lineTo(getWallApproachPose(), getWallPose()), getWallPose(), WALL_INTAKE_TIMEOUT)
                        || stoppedAtWall(getWallPose())) {
                    here = getWallPose();
                    setPathState(PathState.WALL_PICKUP);
                }
                break;

            case WALL_PICKUP: {
                mechanisms.intakeKeepFlywheel();
                primeFlywheel();
                double t = pathTimer.seconds();
                boolean watchTip = getWallTipWaitTime() > 0;
                if (watchTip && !wallSawTip && cellTippingHere()) {
                    wallSawTip = true;
                    Log.i("ThreeCycleAutoBase", String.format(Locale.US, "CELL tipping seen at the wall %.2fs in", t));
                }
                boolean waited = watchTip ? wallSawTip || t >= getWallTipWaitTime()
                        : t >= EXTRA_PICKUP_TIME + getWallWaitTime();
                if (t >= EXTRA_PICKUP_TIME && waited) {
                    startIntakeTail(false);
                    // 2026-12-12 safe run: the preload 0.33 s into the drive away shot a ball at the wall spot
                    tailPreload = false;
                    // Garden side first (first shoot pose), back to pre-shoot pose 2 only if our CELL isn't seen up there.
                    // No time to go around = pre-shoot pose 2, it is closer
                    boolean gardenFirst = watchTip ? wallSawTip : wallGardenFirst();
                    Log.i("ThreeCycleAutoBase", "wall pickup done, to the "
                            + (gardenFirst ? "first shoot pose" : "pre-shoot pose 2") + " first");
                    if (!gardenFirst || !startCross(getFirstShotPose(), FEED_TIME_RETURN)) {
                        setPathState(PathState.WALL_BACK_OUT);
                    }
                }
                break;
            }

            case WALL_BACK_OUT: {
                // Straight back out of the lane to the approach pose, then on toward pre-shoot pose 2 without stopping
                primeFlywheel();
                Pose p = follower.pose();
                Pose approach = getWallApproachPose();
                boolean out = pathStarted && Math.abs(p.x() - approach.x()) < WALL_BACK_OUT_DONE;
                if (runPathTo(() -> lineTo(getWallPose(), approach), approach, WALL_BACK_OUT_TIMEOUT) || out) {
                    here = approach;
                    setPathState(PathState.WALL_TO_SHOOT2);
                }
                break;
            }

            case WALL_TO_SHOOT2:
                primeFlywheel();
                if (runPathTo(this::buildWallToShoot2Path, getPreShootPose2(), WALL_TO_SHOOT2_TIMEOUT)) {
                    here = getPreShootPose2();
                    setPathState(PathState.SHOOT_WALL);
                }
                break;

            case SHOOT_WALL:
                // Shoots only once our CELL here is seen up, moving or not seen up = around to the garden spot
                // (wallShotCrosses false: park instead)
                if (feedStartTime < 0 && waitOrCross(wallShotCrosses() ? getFirstShotPose() : null,
                        FEED_TIME_RETURN, true)) {
                    break;
                }
                if (runShoot(FEED_TIME_2)) {
                    setPathState(extraOrPark());
                }
                break;

            case SHOOT_POS2_PARK_POS:
                parkFlywheel();
                if (!runParkIntake()) {
                    // After the extra flower pickup too: only once the drive away has started
                    // intakeUntilParked = coming from the extra flower
                    double raiseDelay = parkFromVolley3 ? VOLLEY3_FLOWER_RAISE_DELAY
                            : FLOWER_RAISE_DELAY + (intakeUntilParked ? EXTRA_FLOWER_RAISE_EXTRA : 0);
                    if (pathTimer.seconds() > raiseDelay) {
                        mechanisms.raiseFlower();
                    }
                    if (!parkFromPickup) {
                        // From a shoot spot: nothing to pick up on the way
                        intakeTailStart = -1;
                        mechanisms.resetFeeder();
                        mechanisms.stopIntake();
                    } else if (empty) {
                        mechanisms.intakeAndShoot();
                    }
                }
                if (runPathTo(this::buildParkPath, getParkPose(), SHOOT2_TO_PARK_TIMEOUT)) {
                    setPathState(PathState.DONE);
                }
                break;

            case DONE:
                // Flywheel stays on until the auto ends
                if (!runParkIntake()) {
                    // In case the park drive ended before the raise
                    mechanisms.raiseFlower();
                    mechanisms.resetFeeder();
                    mechanisms.stopIntake();
                }
                parkFlywheel();
                if (!follower.isBusy()) {
                    follower.stop();
                }
                break;

            default:
                handleExtraState();
                break;
        }
    }

    // Sent to park from a flower by the deadline: intake PARK_INTAKE_TIME with the flower down, then the flower up and
    // a TRANSFER_TAIL_TIME preload so teleop's first ball is ready. False once done (or never started)
    private boolean runParkIntake() {
        if (parkIntakeStart < 0) {
            return false;
        }
        double t = opModeTimer.seconds() - parkIntakeStart;
        double down = PARK_INTAKE_TIME + (intakeUntilParked ? EXTRA_FLOWER_RAISE_EXTRA : 0);
        if (t < down) {
            mechanisms.lowerFlower();
            mechanisms.intakeKeepFlywheel();
        } else if (t < down + TRANSFER_TAIL_TIME) {
            mechanisms.raiseFlower();
            if (preloaded) {
                mechanisms.intakeKeepFlywheel();
            } else {
                mechanisms.intakeAndShoot();
            }
        } else {
            mechanisms.raiseFlower();
            endFlowerIntake();
            parkIntakeStart = -1;
        }
        return true;
    }

    // Volley 4 shot and not coming from a flower: nothing more to pick up on the way
    private boolean intakeOffAfterLastVolley() {
        return volleysDone >= INTAKE_OFF_AFTER_VOLLEYS && !intakeUntilParked && intakeTailStart < 0;
    }

    // Transfer off, the intake too once INTAKE_ON_VOLLEYS are done or the garden tail is over
    private void stopIntakeIfDone() {
        if (volleysDone < INTAKE_ON_VOLLEYS && !intakeOffForDrive) {
            mechanisms.intakeKeepFlywheel();
        } else {
            mechanisms.resetFeeder();
            mechanisms.stopIntake();
        }
    }

    // Transfer off, the intake too unless it stays on for the park drive or the volleys aren't done
    private void endFlowerIntake() {
        if (pathState != PathState.DONE && (intakeUntilParked || volleysDone < INTAKE_ON_VOLLEYS)) {
            mechanisms.intakeKeepFlywheel();
        } else {
            mechanisms.resetFeeder();
            mechanisms.stopIntake();
        }
    }

    // Flowers, the garden and the wall: the park drive from here keeps the intake on
    private static boolean isPickupSpot(PathState state) {
        switch (state) {
            case WALL_INTAKE:
            case WALL_PICKUP:
            case WALL_BACK_OUT:
                return true;
            default:
                return isAtFlower(state);
        }
    }

    // States where the robot is at a flower picking it up (or driving into it), for the deadline park
    private static boolean isAtFlower(PathState state) {
        switch (state) {
            case SHOOT_POS1_1_INTAKE_POS:
            case INTAKE1:
            case PRE_SHOOT_POS2_SHOOT_POS2:
            case INTAKE2:
            case FLOWER3_PICKUP:
            case BACK_TO_PICKUP:
            case EXTRA_INTAKE:
            case EXTRA_PICKUP:
                return true;
            default:
                return false;
        }
    }

    // Our CELL here reads down or moving, only for autos that go around then
    private boolean hasTippedHere() {
        if (hive == null || !goAroundIfTipped()) {
            return false;
        }
        int state = hive.getState(follower.pose().y());
        return state == HiveTracker.DOWN || state == HiveTracker.MOVING;
    }

    // Our CELL on the robot's side of the field was just read moving or down (Limelight read every call)
    private boolean cellTippingHere() {
        if (hive == null) {
            return false;
        }
        hive.check();
        double y = follower.pose().y();
        int state = hive.getState(y);
        return hive.secondsSinceSeen(y) < pathTimer.seconds()
                && (state == HiveTracker.MOVING || state == HiveTracker.DOWN);
    }

    // Went around from the park wall pickup to this volley
    protected boolean crossedFromWall() { return crossFromWall; }

    // Robot stands aimed at our CELL here, so not seeing its tags means it is down
    private boolean aimedAtCell() {
        switch (pathState) {
            case SHOOT_PRELOAD1:
            case SHOOT_PRELOAD2:
            case SHOOT_PRELOAD3:
            case SHOOT_RETURN:
            case SHOOT_WALL:
            case SHOOT_CROSS:
            case WAIT_FOR_TIP:
                return true;
            default:
                return false;
        }
    }

    // Volley RPM if these balls get shot, otherwise the park RPM
    private void runExtraIntake(boolean preload) {
        if (preload) {
            mechanisms.intakeAndShoot();
        } else {
            mechanisms.intakeKeepFlywheel();
        }
        if (afterExtraPickup() == PathState.SHOOT_POS2_PARK_POS) {
            parkFlywheel();
        } else {
            primeFlywheel();
        }
    }

    public void setPathState(PathState newState) {
        Log.i("ThreeCycleAutoBase", "state " + pathState + " -> " + newState);
        if (newState == PathState.WALL_PICKUP) {
            wallSawTip = false;
        }
        noTimeToCross = false;
        parkFromVolley3 = newState == PathState.SHOOT_POS2_PARK_POS && pathState == PathState.SHOOT_PRELOAD3;
        if (newState == PathState.SHOOT_POS2_PARK_POS && pathState != PathState.SHOOT_POS2_PARK_POS) {
            parkFromPickup = isPickupSpot(pathState);
            Log.i("ThreeCycleAutoBase", "park from " + pathState + ", intake " + (parkFromPickup ? "on" : "off"));
        }
        pathState = newState;
        pathStarted = false;
        feedStartTime = -1;
        relocalizeStage = RelocalizeStage.LOOKING;
        relocalizeStartTime = -1;
        rpmCorrection = 0;
        volleyHeading = Double.NaN;
        oldReadySince = -1;
        checkWaitSince = -1;
        checkGivenUp = false;
        sawMovingHere = false;
        intakeOffForDrive = false;
        if (hive != null) {
            hive.setTrackPose(false);
        }
        pathTimer.reset();
    }

    // ---------------- OpMode ----------------

    @Override
    public void init() {
        Log.i("ThreeCycleAutoBase", "init");
        // Bulk caching to shorten loop time. MANUAL does one hub read per loop, AUTO does another one every time
        // the same motor is read twice in a loop (the flywheel RPM is read several times)
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        AutoEndSave.setUp(this);
        // Autos shoot with the older settings, even right after a teleop that used SweepShotConfig
        SweepShotConfig.apply(SweepShotConfig.USE_BY_DEFAULT);
        TeleOpData.setAutoAlliance(isRed());
        pathTimer = new Timer();
        opModeTimer = new Timer();
        follower = Constants.createFollower(hardwareMap);
        mechanisms = new AutoMechanisms(hardwareMap);
        shotCounter = new ShotCounter(mechanisms.getFlywheel());
        if (USE_SHOOT_CHECK) {
            // The shoot check's model, the saved table or one built in the background like teleop
            ShotCalculator.loadOrBuildModelTable();
        }
        follower.setPose(getStartPose());
        here = getStartPose();
        mechanisms.raiseFlower();
        hive = null;
        if (usesLimelight()) {
            try {
                hive = new HiveTracker(hardwareMap, isRed());
            } catch (RuntimeException e) {
                // No Limelight in the config: every CELL counts as up and the three cycle never returns
                Log.e("ThreeCycleAutoBase", "no Limelight, HIVE checks are off", e);
            }
        }
        pathState = getFirstState();
        driveLog = new DriveLog(hardwareMap, getClass().getSimpleName());
    }

    @Override
    public void init_loop() {
        clearBulkCache();
        // The Pinpoint keeps the last op mode's position, keep writing the start pose until it reads it
        checkStartPose("init");
        Pose p = follower.pose();
        telemetry.addData("Pose vs start", String.format(Locale.US, "%.1f in, %.1f deg off (rewritten %d times)",
                Math.hypot(p.x() - getStartPose().x(), p.y() - getStartPose().y()),
                Math.toDegrees(turnSize(p.heading(), getStartPose().heading())), startPoseWrites));
        // Keeps the saved HIVE state current before the start
        if (hive != null) {
            hive.update();
            telemetry.addData("HIVE CELL at start", HiveTracker.name(hive.getState(getStartPose().y())));
        } else if (usesLimelight()) {
            telemetry.addLine("No Limelight, HIVE checks are off");
        }
        telemetry.update();
    }

    // MANUAL bulk caching: new motor readings once per loop
    private void clearBulkCache() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }

    // Reads the Pinpoint (no drive commands) and writes the start pose again if it is off.
    // Only while the robot sits at the start pose
    private void checkStartPose(String when) {
        follower.localizer.update();
        Pose p = follower.pose();
        Pose start = getStartPose();
        double off = Math.hypot(p.x() - start.x(), p.y() - start.y());
        double turn = turnSize(p.heading(), start.heading());
        if (off > START_POSE_TOLERANCE || turn > Math.toRadians(START_HEADING_TOLERANCE_DEG)) {
            startPoseWrites++;
            Log.w("ThreeCycleAutoBase", String.format(Locale.US,
                    "%s: Pinpoint at (%.1f, %.1f, %.1f deg), %.1f in / %.1f deg off the start pose, writing it again",
                    when, p.x(), p.y(), Math.toDegrees(p.heading()), off, Math.toDegrees(turn)));
            // Far off: a step toward the start pose the driver accepts, the next check goes the rest of the way
            double x = p.x() + clamp(start.x() - p.x(), PINPOINT_MAX_WRITE_STEP);
            double y = p.y() + clamp(start.y() - p.y(), PINPOINT_MAX_WRITE_STEP);
            follower.setPose(new Pose(x, y, start.heading()));
        }
    }

    private static double clamp(double v, double limit) {
        return Math.max(-limit, Math.min(limit, v));
    }

    @Override
    public void start() {
        // A few tries, a far-off Pinpoint (play pressed right after init) takes two steps
        for (int i = 0; i < 3; i++) {
            checkStartPose("start");
        }
        Pose p = follower.pose();
        Log.i("ThreeCycleAutoBase", String.format(Locale.US, "start pose (%.1f, %.1f, %.1f deg), rewritten %d times",
                p.x(), p.y(), Math.toDegrees(p.heading()), startPoseWrites));
        opModeTimer.reset();
        lastLogTime = 0;
        lastVelocityTime = -1;
        velX = velY = accelX = accelY = turnRate = 0;
        pathReports.clear();
        here = getStartPose();
        parkDeadlineHere = null;
        endStopped = false;
        extraDone = false;
        volleysDone = 0;
        preloaded = false;
        parkIntakeStart = -1;
        feedingThrough = false;
        intakeTailStart = -1;
        gardenTail = false;
        intakeOffForDrive = false;
        crossTarget = null;
        intakeUntilParked = false;
        parkFromPickup = false;
        empty = false;
        mechanisms.setFlywheelBrake(true);
        setPathState(getFirstState());
    }

    // Past PARK_END_TIME: drive off so it never moves after the auto, everything off if not parked. Pose kept for teleop
    private void runEndStop() {
        if (!endStopped) {
            endStopped = true;
            follower.stop();
            follower.drivetrain.stop();
            Pose p = follower.pose();
            if (pathState != PathState.DONE) {
                mechanisms.reset();
                Log.w("ThreeCycleAutoBase", String.format(Locale.US,
                        "not parked by %.1fs (%s), motors off at (%.1f, %.1f, %.1f deg)", PARK_END_TIME, pathState,
                        p.x(), p.y(), Math.toDegrees(p.heading())));
            } else {
                Log.i("ThreeCycleAutoBase", String.format(Locale.US, "%.1fs, parked, drive off", PARK_END_TIME));
            }
        }
        // Odometry only, no drive commands
        follower.localizer.update();
        follower.drivetrain.stop();
        if (pathState == PathState.DONE) {
            mechanisms.update();
        }
        Pose pose = follower.pose();
        // Ran to its end, not cut off
        TeleOpData.setAutoEndPose(pose, true, follower.velocity().vx, follower.velocity().vy);
        driveLog.record(opModeTimer.seconds(), "END_STOP", pathTimer.seconds(), follower);
        telemetry.addData("Path State", pathState + (pathState == PathState.DONE ? " (drive off)" : " (not parked, all off)"));
        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.update();
    }

    @Override
    public void loop() {
        clearBulkCache();
        if (endStopped || opModeTimer.seconds() >= PARK_END_TIME) {
            runEndStop();
            return;
        }
        follower.update();
        if (USE_SHOOT_CHECK) {
            updateVelocity();
        }
        if (hive != null) {
            hive.setWatchedCell(aimedAtCell() ? follower.pose().y() : Double.NaN);
            hive.update();
        }
        statePathUpdate();
        IntakeJamGuard jamGuard = mechanisms.intakeJamGuard;
        driveLog.setMechanisms(mechanisms.getIntakeSent(), jamGuard.getCurrent(),
                jamGuard.isReversing() ? 1 : jamGuard.gaveUp() ? 2 : 0, mechanisms.isFeederOn(),
                mechanisms.getFlowerPosition());
        driveLog.setFlywheel(mechanisms.getFlywheelRPM(), mechanisms.getFlywheelTargetRPM(),
                mechanisms.isFlywheelRamping());
        driveLog.record(opModeTimer.seconds(), pathState.toString(), pathTimer.seconds(), follower);
        // Here, not in statePathUpdate, so autos that replace a state (SafeAuto's park transfer) still raise it
        if (flowerRaisePending && pathTimer.seconds() >= flowerRaiseDelay) {
            flowerRaisePending = false;
            mechanisms.raiseFlower();
        }
        runIntakeTail();
        mechanisms.update();
        // Kept up to date every loop so teleop gets the pose even if stop() is skipped
        Pose pose = follower.pose();
        TeleOpData.setAutoEndPose(pose, pathState == PathState.DONE, follower.velocity().vx, follower.velocity().vy);

        telemetry.addData("Path State", pathState.toString());
        telemetry.addData("Follower busy", follower.isBusy());
        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(pose.heading()));
        telemetry.addData("Path Time", pathTimer.seconds());
        telemetry.addData("Auto Time", opModeTimer.seconds());
        telemetry.addData("intake motor", mechanisms.intakeMotor.getVelocity());
        telemetry.addData("flywheel rpm", mechanisms.getFlywheelRPM());
        if (hive != null) {
            telemetry.addData("HIVE CELL here", HiveTracker.name(hive.getState(pose.y())));
            telemetry.addData("HIVE CELL first shot", HiveTracker.name(hive.getState(getFirstShotPose().y())));
        }
        for (String report : pathReports) {
            telemetry.addLine(report);
        }
        telemetry.update();

        // Only log a few times a second
        double now = opModeTimer.seconds();
        if (now - lastLogTime >= 0.25) {
            lastLogTime = now;
            Log.i("loop", "state=" + pathState + " x=" + pose.x()
                    + " y=" + pose.y()
                    + " heading=" + pose.heading()
                    + " pathTime=" + pathTimer.seconds()
                    + " busy=" + follower.isBusy()
                    + (hive != null ? " hiveHere=" + HiveTracker.name(hive.getState(pose.y()))
                    + " cellLow=" + HiveTracker.name(hive.getState(0)) + "/" + ageText(hive.secondsSinceSeen(0))
                    + " cellHigh=" + HiveTracker.name(hive.getState(144)) + "/" + ageText(hive.secondsSinceSeen(144))
                    : ""));
        }
    }

    // Seconds since a CELL was read for the log, "never" if not yet
    private static String ageText(double seconds) {
        return Double.isInfinite(seconds) ? "never" : String.format(Locale.US, "%.1fs", seconds);
    }

    @Override
    public void stop() {
        // Teleop starts its field position from where the robot stops rolling
        AutoEndSave.settleAndSave(follower, hubs, hardwareMap, pathState == PathState.DONE || endStopped);
        mechanisms.reset();
        if (hive != null) {
            hive.stop();
        }
        if (driveLog != null) driveLog.save();
    }

    // Pose at (x, y) turned so the shooter faces our CELL on that side, from the teleop aim math
    protected static Pose aimedPose(double x, double y, boolean red) {
        double heading = 0;
        // The shooter is off the robot's center, so the heading takes a few passes to settle
        for (int i = 0; i < 3; i++) {
            heading = ShotCalculator.solve(x, y, heading, 0, 0, 0, 0, 0, red).heading;
        }
        // Without teleop's AIM_TRIM_DEG: volley 1 went in centered at the model's own aim (2026-12-04), the trim is for
        // teleop's shots
        heading -= Math.toRadians(ShotCalculator.AIM_TRIM_DEG);
        return new Pose(x, y, Math.IEEEremainder(heading, 2 * Math.PI));
    }

    // Standing still RPM for a shot from this pose, from the teleop RPM math
    protected static double aimedRPM(Pose pose, boolean red) {
        // Same RPM as teleop, trim included: the model is fitted to volley 1 (191 at Red shoot pose 1)
        return ShotCalculator.solve(pose.x(), pose.y(), pose.heading(), 0, 0, 0, 0, 0, red).rpm;
    }
}
