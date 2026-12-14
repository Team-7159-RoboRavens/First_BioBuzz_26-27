package org.firstinspires.ftc.teamcode.TeleOp;

import android.util.Log;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Autonomous.SimpleParkBase;
import org.firstinspires.ftc.teamcode.ButtonMaps.WorkingBotButtonMap;
import org.firstinspires.ftc.teamcode.Localization.KalmanPositionFilter;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Shooter.ShotCalculator;
import org.firstinspires.ftc.teamcode.Shooter.ShotCounter;

import java.util.ArrayList;
import java.util.Formatter;
import java.util.List;
import java.util.Locale;

// Checks how closely the flywheel RPM and robot heading match their targets when balls leave during an LT strafe.
// Start in the corner by our park spot (same as SimpleParkBase) with 4 balls loaded. On play the robot runs the teleop
// LT strafe, after STRAFE_SECONDS on the line it shoots like g1 right bumper until BALLS shots count, then stops on
// the line straight in front of the HIVE, still aiming, for HOLD_SECONDS so the Limelight's noise sitting still shows.
// Every loop logs the Limelight pose and tag distance when it solved a frame, plus an odometry-only path (the same
// filter fed only the Pinpoint) so the filtered, odometry and Limelight paths can be plotted together.
// g2 tags where each ball went, right after it lands: first the direction on the dpad (up = long, down = short,
// left / right as the driver sees it, any mix in any order), then how far, which ends the tag: x = a little off but
// still in, y = hit the rim or up to 4 in past it, b = 4-8 in past, a = more than 8. Left stick all the way left = in.
// Every g2 dpad / x / y / a / b press and release is saved with its time and the shot count in strafe_shoot_tags.csv,
// so tags are matched to the counted balls by hand afterwards.
// The versions (see subclasses) only feed away from or near the strafe ends, pick the speed and line at init, or drive
// toward and away from the HIVE instead of along the line.
// Moving the g1 sticks takes over like in teleop. Saves <test>_<alliance>_<MMdd_HHmmss>_loops.csv (every loop), _shots.csv
// (one row per ball, the last loop before its RPM dip) and _tags.csv in FIRST/settings. Logcat StrafeShoot
public abstract class StrafeShootTest extends TeleOpWorkingBot {
    // ---------------- Tuning ----------------
    // Seconds strafing on the line before the first shot, so the aim and RPM settle
    public static double STRAFE_SECONDS = 3;
    public static int BALLS = 4;
    // Gives up shooting after this many seconds (feed zone versions feed less of the time, see shootTimeout())
    public static double SHOOT_TIMEOUT = 8;
    public static double ZONE_SHOOT_TIMEOUT = 20;
    // Keeps feeding and strafing this long after the last counted ball, so its dip is logged and a miscounted ball
    // still gets out. Balls left 0.8-1.2 s apart on 2026-11-30, and 0.4 s left the 4th ball in
    // 2026-12-12: 1.5 -> 0.75, faster transfer servo
    public static double AFTER_LAST_SHOT = 0.75;
    // Seconds sitting still in front of the HIVE at the end. The time to drive there is not counted
    public static double HOLD_SECONDS = 10;
    // Counts as arrived in front of the HIVE this close, inches, and below this speed, in/s
    public static double HOLD_ARRIVE_DISTANCE = 1;
    public static double HOLD_ARRIVE_SPEED = 1;
    // Feed zone versions: "near the ends" is within this many inches of the turnaround, where it slows and speeds up
    public static double END_ZONE = 12;
    // Speed version: the choices for STRAFE_POWER and STRAFE_LINE_DISTANCE (g2 dpad at init)
    public static double[] SPEED_CHOICES = {0.4, 0.6, 0.8, 1.0};
    public static double[] LINE_CHOICES = {40, 48, 54};
    // ----------------------------------------

    // Which part of the strafe it feeds in
    protected enum FeedZone { ANY, AWAY_FROM_ENDS, NEAR_ENDS }

    protected FeedZone feedZone() { return FeedZone.ANY; }
    // True = choose STRAFE_POWER and STRAFE_LINE_DISTANCE with g2 dpad at init
    protected boolean chooseSpeed() { return false; }
    // True = drive toward and away from the HIVE instead of along the strafe line
    protected boolean radial() { return false; }
    protected String testName() { return "strafe"; }

    private double shootTimeout() {
        return feedZone() == FeedZone.ANY ? SHOOT_TIMEOUT : ZONE_SHOOT_TIMEOUT;
    }

    private enum Stage { TO_LINE, STRAFE, SHOOT, TO_HOLD, HOLD, DONE }
    private Stage stage = Stage.TO_LINE;
    private final ElapsedTime runTime = new ElapsedTime();
    private final ElapsedTime stageTime = new ElapsedTime();
    private double lastShotTime = -1;
    private int shotsAtShootStart = 0;
    private int lastShots = 0;
    // Start of this run's file names, set at play
    private String fileBase = null;

    private TestButtonMap testBm;
    // Same filter with no Limelight, to compare against
    private KalmanPositionFilter odometryOnly;
    private final ElapsedTime odometryTime = new ElapsedTime();

    // Speed version: chosen indexes, and the settings to put back at stop (they are static and outlive the op mode)
    // Starts at 0.8 (the teleop strafe power) and 48 in
    private int speedChoice = 2, lineChoice = 1;
    private double savedStrafePower = Double.NaN, savedLineDistance = Double.NaN;
    private boolean lastInitUp, lastInitDown, lastInitLeft, lastInitRight;

    // Recent loops, to find the one just before a ball's dip
    private static final int HISTORY = 64;
    private final double[][] history = new double[HISTORY][];
    private int historyCount = 0;
    private static final int COLUMNS = 34;
    // stage: 0 to line, 1 strafe, 2 shoot, 3 to hold, 4 hold. The ll_ columns are blank on loops without a new
    // Limelight solve, and ll_x, ll_y, ll_heading_deg are blank if that frame gave no pose.
    // odo_ is the Pinpoint-only path, pos_sigma the filter's 1 sigma in inches,
    // ll_result 0 no pose, 1 used, 2 rejected as an outlier, 3 reset the estimate. ax, ay = robot acceleration in/s^2,
    // end_dist = inches to the nearer end of the strafe line, feeding = 1 while the test feeds
    private static final String HEADER = "time_s,stage,x,y,heading_deg,vx,vy,turn_dps,target_heading_deg,heading_err_deg,"
            + "target_rpm,rpm,rpm_err,distance,opening_distance,flight_s,clearance,from_model,shots,"
            + "ll_solved,ll_x,ll_y,ll_heading_deg,ll_tag_distance,ll_single_tag,"
            + "odo_x,odo_y,odo_heading_deg,pos_sigma,ll_result,ax,ay,end_dist,feeding\n";

    private final StringBuilder loopLog = new StringBuilder(HEADER);
    private final Formatter loopFormatter = new Formatter(loopLog, Locale.US);
    private int loopRows = 0;
    private static final int MAX_LOOP_ROWS = 8000;

    // One per counted ball, written at the end
    private static class Ball {
        double[] row;
        double dipMin;
        int loopsBefore;
        // Mean RPM / target of the near-target loops up to ShotCounter.PRE_DIP_AVERAGE_TIME before the dip, the dip
        // start time (halfway to the next loop less ShotCounter.VELOCITY_LAG), heading and heading error then
        double preRpm, preTarget, dipTime, dipHeading, dipHeadingErr;
    }
    private final List<Ball> ballList = new ArrayList<>();
    private static final int TAG_LONG = 1, TAG_SHORT = 2, TAG_LEFT = 4, TAG_RIGHT = 8;
    // g2 buttons watched for tags, in the order of the bits below
    private static final String[] TAG_BUTTONS = {"dpad_up", "dpad_down", "dpad_left", "dpad_right", "x", "y", "b", "a"};
    // What x / y / b / a mean as the end of a tag
    private static final String[] SIZE_NAMES = {"a little (in)", "rim to 4 in", "4-8 in", "8+ in"};
    private boolean[] lastButtons = new boolean[TAG_BUTTONS.length];
    // Every press / release and every finished tag: time_s, kind, what, shots counted then, stage
    private final StringBuilder tagLog = new StringBuilder("time_s,kind,what,shots_counted,stage\n");
    // Direction bits pressed since the last finished tag
    private int pendingDirection = 0;
    private int tagCount = 0;
    private String lastTagText = "";
    private boolean inStickDown = false;

    // Per ball errors for the summary
    private int balls = 0;
    private double sumRpmErr, sumAbsRpmErr, maxAbsRpmErr, sumHeadingErr, sumAbsHeadingErr, maxAbsHeadingErr;
    // Limelight poses while holding still, for the spread. Headings are kept as offsets from the first one
    private int holdPoses = 0, holdSingleTag = 0;
    private double holdFirstHeading, holdSumX, holdSumXX, holdSumY, holdSumYY, holdSumH, holdSumHH, holdSumDist;
    private double holdMinX = Double.POSITIVE_INFINITY, holdMaxX = Double.NEGATIVE_INFINITY;
    private double holdMinY = Double.POSITIVE_INFINITY, holdMaxY = Double.NEGATIVE_INFINITY;

    // Strafe and shoot come from the test instead of g1's LT and right bumper. g2's dpad and B are the tags here, so
    // the RPM mode (dpad up / down) and ball count buttons are off: always the automatic RPM
    static class TestButtonMap extends WorkingBotButtonMap {
        boolean strafe, shoot, radial;
        double holdX = Double.NaN;

        TestButtonMap(OpMode op, Robot r, boolean red) {
            super(op, r, red);
        }

        @Override protected boolean isStrafeHeld() { return strafe; }
        @Override protected boolean isShootHeld() { return shoot; }
        @Override protected boolean isAutoShootAllowed() { return false; }
        @Override protected double getStrafeHoldX() { return holdX; }
        @Override protected boolean isRadialStrafe() { return radial; }
        @Override protected boolean ballCountButtonsEnabled() { return false; }
        @Override protected boolean isFlowerHeld() { return false; }
        @Override protected boolean isWiggleHeld() { return false; }
        @Override protected String getRPMModeName() { return "auto (test)"; }

        @Override
        protected double getShooterRPM() {
            ShotCalculator.Shot s = getShot();
            return s != null && s.valid ? s.rpm : FIXED_RPM;
        }
    }

    @Override
    protected WorkingBotButtonMap createButtonMap() {
        // Always from the corner, even after an auto
        // In memory only, the saved file stays the auto's
        TeleOpData.autoEndPose = isRed() ? SimpleParkBase.RED_START : SimpleParkBase.BLUE_START;
        TeleOpData.autoEndNanos = System.nanoTime();
        TeleOpData.autoFinished = true;
        TeleOpData.autoRed = isRed();
        odometryOnly = new KalmanPositionFilter(TeleOpData.autoEndPose);
        testBm = new TestButtonMap(this, robot, isRed());
        testBm.radial = radial();
        return testBm;
    }

    @Override
    public void init_loop() {
        super.init_loop();
        if (chooseSpeed()) {
            // g2 dpad up / down = speed, left / right = line distance. Own edge detection, so no press is lost
            boolean up = gamepad2.dpad_up, down = gamepad2.dpad_down, left = gamepad2.dpad_left, right = gamepad2.dpad_right;
            if (up && !lastInitUp) speedChoice = Math.min(SPEED_CHOICES.length - 1, speedChoice + 1);
            if (down && !lastInitDown) speedChoice = Math.max(0, speedChoice - 1);
            if (right && !lastInitRight) lineChoice = Math.min(LINE_CHOICES.length - 1, lineChoice + 1);
            if (left && !lastInitLeft) lineChoice = Math.max(0, lineChoice - 1);
            lastInitUp = up;
            lastInitDown = down;
            lastInitLeft = left;
            lastInitRight = right;
            telemetry.addData("Speed (g2 dpad up/down)", "STRAFE_POWER %.2f", SPEED_CHOICES[speedChoice]);
            telemetry.addData("Line (g2 dpad left/right)", "%.0f in from the center", LINE_CHOICES[lineChoice]);
        }
        telemetry.addData("Test", "%s, feeds %s. g2 tags: dpad = direction (up long, down short, left, right), then "
                + "x a little (in) / y rim to 4 in / b 4-8 in / a 8+ in. Left stick full left = in", testName(), feedZone());
    }

    @Override
    public void start() {
        if (chooseSpeed()) {
            savedStrafePower = WorkingBotButtonMap.STRAFE_POWER;
            savedLineDistance = WorkingBotButtonMap.STRAFE_LINE_DISTANCE;
            WorkingBotButtonMap.STRAFE_POWER = SPEED_CHOICES[speedChoice];
            WorkingBotButtonMap.STRAFE_LINE_DISTANCE = LINE_CHOICES[lineChoice];
        }
        // Own file names per test, alliance, speed choice and start time, so runs in a row don't overwrite each other
        String name = testName().replaceAll("[^A-Za-z0-9]+", "_") + "_" + (isRed() ? "red" : "blue");
        if (chooseSpeed()) {
            name += String.format(Locale.US, "_p%.0f_line%.0f", SPEED_CHOICES[speedChoice] * 100,
                    LINE_CHOICES[lineChoice]);
        }
        fileBase = name + "_" + new java.text.SimpleDateFormat("MMdd_HHmmss", Locale.US).format(new java.util.Date());
        runTime.reset();
        stageTime.reset();
        stage = Stage.TO_LINE;
        testBm.strafe = true;
    }

    @Override
    public void loop() {
        updateStage();
        super.loop();
        record();
        updateTags();
        telemetry.addData("Test", "%s %s, %.1f s, balls counted %d of %d, tags %d", testName(), stage,
                stageTime.seconds(), balls, BALLS, tagCount);
        if (pendingDirection != 0) {
            telemetry.addData("Tag", "%s ... (x / y / b / a for how far)", directionName(pendingDirection));
        }
        if (tagCount > 0) {
            telemetry.addData("Last tag", "%d: %s", tagCount, lastTagText);
        }
        if (balls > 0) {
            telemetry.addData("RPM error", "avg %.1f, avg size %.1f, max %.1f", sumRpmErr / balls,
                    sumAbsRpmErr / balls, maxAbsRpmErr);
            telemetry.addData("Heading error", "avg %.2f deg, avg size %.2f deg, max %.2f deg", sumHeadingErr / balls,
                    sumAbsHeadingErr / balls, maxAbsHeadingErr);
        }
        if (holdPoses > 0) {
            telemetry.addData("Limelight still", holdSummary());
        }
    }

    // g2 tags: every press and release is logged. Dpad presses add to the direction, x / y / b / a end the tag with
    // how far off it was, left stick full left = in. Two dpad buttons can register in either order
    private void updateTags() {
        double now = runTime.seconds();
        boolean[] buttons = {gamepad2.dpad_up, gamepad2.dpad_down, gamepad2.dpad_left, gamepad2.dpad_right,
                gamepad2.x, gamepad2.y, gamepad2.b, gamepad2.a};
        for (int i = 0; i < buttons.length; i++) {
            boolean pressed = buttons[i] && !lastButtons[i];
            if (buttons[i] != lastButtons[i]) {
                tagLog.append(String.format(Locale.US, "%.3f,%s,%s,%d,%s\n", now, pressed ? "press" : "release",
                        TAG_BUTTONS[i], testBm.getShotsCounted(), stage));
            }
            lastButtons[i] = buttons[i];
            if (!pressed) {
                continue;
            }
            if (i < 4) {
                pendingDirection |= 1 << i;
            } else if (i == 4 && pendingDirection == 0) {
                // x alone isn't a tag any more (the left stick is "in"), only its press is logged
                continue;
            } else {
                // x / y / b / a: the size, ends the tag
                String size = SIZE_NAMES[i - 4];
                // No commas, it goes in a CSV column
                String text = pendingDirection == 0
                        ? "no direction - " + size
                        : directionName(pendingDirection) + " - " + size;
                addTag(now, text);
                pendingDirection = 0;
            }
        }
        // Left stick all the way left = the ball went in (drops a direction being pressed, it was a mistake)
        double stickX = gamepad2.left_stick_x;
        if (!inStickDown && stickX < -WorkingBotButtonMap.IN_STICK) {
            inStickDown = true;
            tagLog.append(String.format(Locale.US, "%.3f,press,stick_left,%d,%s\n", now, testBm.getShotsCounted(),
                    stage));
            addTag(now, pendingDirection != 0 ? "in (dropped " + directionName(pendingDirection) + ")" : "in");
            pendingDirection = 0;
        } else if (inStickDown && stickX > -WorkingBotButtonMap.STICK_REARM) {
            inStickDown = false;
            tagLog.append(String.format(Locale.US, "%.3f,release,stick_left,%d,%s\n", now, testBm.getShotsCounted(),
                    stage));
        }
    }

    private void addTag(double now, String text) {
        tagCount++;
        lastTagText = text;
        tagLog.append(String.format(Locale.US, "%.3f,tag,%s,%d,%s\n", now, text, testBm.getShotsCounted(), stage));
    }

    // long / short then left / right, joined with spaces
    private static String directionName(int bits) {
        StringBuilder s = new StringBuilder();
        if ((bits & TAG_LONG) != 0) s.append("long ");
        if ((bits & TAG_SHORT) != 0) s.append("short ");
        if ((bits & TAG_LEFT) != 0) s.append("left ");
        if ((bits & TAG_RIGHT) != 0) s.append("right ");
        return s.toString().trim();
    }

    // Spread of the Limelight pose while holding still
    private String holdSummary() {
        int n = holdPoses;
        double sx = Math.sqrt(Math.max(0, holdSumXX / n - (holdSumX / n) * (holdSumX / n)));
        double sy = Math.sqrt(Math.max(0, holdSumYY / n - (holdSumY / n) * (holdSumY / n)));
        double sh = Math.sqrt(Math.max(0, holdSumHH / n - (holdSumH / n) * (holdSumH / n)));
        return String.format(Locale.US, "%d poses at %.1f in from the tags (%d one tag): x sd %.2f in, range %.2f; "
                        + "y sd %.2f in, range %.2f; heading sd %.2f deg",
                n, holdSumDist / n, holdSingleTag, sx, holdMaxX - holdMinX, sy, holdMaxY - holdMinY, sh);
    }

    private void addHoldPose(Pose ll, double tagDistance, boolean singleTag) {
        double x = ll.x();
        double y = ll.y();
        if (holdPoses == 0) {
            holdFirstHeading = ll.heading();
        }
        double h = Math.toDegrees(Math.IEEEremainder(ll.heading() - holdFirstHeading, 2 * Math.PI));
        holdPoses++;
        if (singleTag) {
            holdSingleTag++;
        }
        holdSumX += x;
        holdSumXX += x * x;
        holdSumY += y;
        holdSumYY += y * y;
        holdSumH += h;
        holdSumHH += h * h;
        holdSumDist += tagDistance;
        holdMinX = Math.min(holdMinX, x);
        holdMaxX = Math.max(holdMaxX, x);
        holdMinY = Math.min(holdMinY, y);
        holdMaxY = Math.max(holdMaxY, y);
    }

    // True if this loop is in the part of the strafe the test feeds in
    private boolean inFeedZone() {
        double end = testBm.getEndDistance();
        switch (feedZone()) {
            case AWAY_FROM_ENDS:
                return !Double.isNaN(end) && end > END_ZONE;
            case NEAR_ENDS:
                return !Double.isNaN(end) && end <= END_ZONE;
            default:
                return true;
        }
    }

    private void updateStage() {
        int shots = testBm.getShotsCounted();
        switch (stage) {
            case TO_LINE:
                if (testBm.isStrafing()) {
                    setStage(Stage.STRAFE);
                }
                break;
            case STRAFE:
                if (stageTime.seconds() >= STRAFE_SECONDS) {
                    shotsAtShootStart = shots;
                    setStage(Stage.SHOOT);
                }
                break;
            case SHOOT:
                testBm.shoot = inFeedZone();
                boolean allOut = shots - shotsAtShootStart >= BALLS
                        && runTime.seconds() - lastShotTime >= AFTER_LAST_SHOT;
                if (allOut || stageTime.seconds() >= shootTimeout()) {
                    testBm.shoot = false;
                    // Straight in front of our HIVE, on the strafe line (the radial version holds at RADIAL_HOLD)
                    testBm.holdX = 72 + (isRed() ? -ShotCalculator.HIVE_X_FROM_CENTER : ShotCalculator.HIVE_X_FROM_CENTER);
                    setStage(Stage.TO_HOLD);
                }
                break;
            case TO_HOLD:
                KalmanPositionFilter.FieldPosition p = testBm.getLastPosition();
                boolean there = p != null && Math.abs(p.xInches - testBm.holdX) < HOLD_ARRIVE_DISTANCE
                        && Math.hypot(testBm.getVelX(), testBm.getVelY()) < HOLD_ARRIVE_SPEED;
                if (there || stageTime.seconds() >= SHOOT_TIMEOUT) {
                    setStage(Stage.HOLD);
                }
                break;
            case HOLD:
                if (stageTime.seconds() >= HOLD_SECONDS) {
                    testBm.strafe = false;
                    testBm.holdX = Double.NaN;
                    setStage(Stage.DONE);
                    save();
                }
                break;
            case DONE:
                break;
        }
    }

    private void setStage(Stage next) {
        stage = next;
        stageTime.reset();
        Log.i("StrafeShoot", "stage " + next + " at " + String.format(Locale.US, "%.2f", runTime.seconds()));
    }

    // One sample per loop, plus a ball when the shot counter goes up
    private void record() {
        KalmanPositionFilter.FieldPosition odo = odometryOnly.update(testBm.getPinpointXMm(), testBm.getPinpointYMm(),
                testBm.getPinpointHeading(), odometryTime.seconds());
        odometryTime.reset();
        ShotCalculator.Shot shot = testBm.getShot();
        KalmanPositionFilter.FieldPosition p = testBm.getLastPosition();
        if (p == null || vals == null) {
            return;
        }
        boolean valid = shot != null && shot.valid;
        double rpm = robot.getShootRPM();
        double targetRpm = vals[0];
        double[] row = new double[COLUMNS];
        row[0] = runTime.seconds();
        row[1] = stage.ordinal();
        row[2] = p.xInches;
        row[3] = p.yInches;
        row[4] = Math.toDegrees(p.headingRadians);
        row[5] = testBm.getVelX();
        row[6] = testBm.getVelY();
        row[7] = Math.toDegrees(testBm.getTurnRate());
        row[8] = valid ? Math.toDegrees(shot.heading) : Double.NaN;
        row[9] = valid ? Math.toDegrees(testBm.getHeadingError()) : Double.NaN;
        row[10] = targetRpm;
        row[11] = rpm;
        row[12] = rpm - targetRpm;
        row[13] = valid ? shot.distance : Double.NaN;
        row[14] = valid ? shot.openingDistance : Double.NaN;
        row[15] = valid ? shot.flightTime : Double.NaN;
        row[16] = valid ? shot.clearance : Double.NaN;
        row[17] = valid && shot.fromModel ? 1 : 0;
        row[18] = testBm.getShotsCounted();
        boolean solved = testBm.isLimelightSolved();
        Pose ll = solved ? testBm.getLastLimelightPose() : null;
        row[19] = solved ? 1 : Double.NaN;
        row[20] = ll != null ? ll.x() : Double.NaN;
        row[21] = ll != null ? ll.y() : Double.NaN;
        row[22] = ll != null ? Math.toDegrees(ll.heading()) : Double.NaN;
        row[23] = solved ? testBm.getLimelightTagDistance() : Double.NaN;
        row[24] = solved ? (testBm.isLimelightSingleTag() ? 1 : 0) : Double.NaN;
        row[25] = odo.xInches;
        row[26] = odo.yInches;
        row[27] = Math.toDegrees(odo.headingRadians);
        row[28] = testBm.getPositionSigma();
        row[29] = testBm.getLimelightResult();
        row[30] = testBm.getAccelX();
        row[31] = testBm.getAccelY();
        row[32] = testBm.getEndDistance();
        row[33] = testBm.shoot ? 1 : 0;
        if (stage == Stage.HOLD && ll != null) {
            addHoldPose(ll, row[23], row[24] == 1);
        }
        history[historyCount % HISTORY] = row;
        historyCount++;
        if (stage != Stage.DONE && loopRows < MAX_LOOP_ROWS) {
            appendRow(loopFormatter, row);
            loopLog.append('\n');
            loopRows++;
        }

        int shots = testBm.getShotsCounted();
        if (shots > lastShots) {
            lastShotTime = runTime.seconds();
            if (stage == Stage.SHOOT) {
                logBall();
            }
        }
        lastShots = shots;
    }

    // The ball left on the last loop with the RPM still near its target before this dip
    private void logBall() {
        int newest = historyCount - 1;
        int oldest = Math.max(0, historyCount - HISTORY);
        double dipMin = Double.POSITIVE_INFINITY;
        int i = newest;
        while (i >= oldest && history[i % HISTORY][11] < history[i % HISTORY][10] - ShotCounter.RECOVER_RPM) {
            dipMin = Math.min(dipMin, history[i % HISTORY][11]);
            i--;
        }
        if (i < oldest) {
            i = oldest;
        }
        double[] row = history[i % HISTORY];
        balls++;
        double rpmErr = row[12];
        double headingErr = row[9];
        sumRpmErr += rpmErr;
        sumAbsRpmErr += Math.abs(rpmErr);
        maxAbsRpmErr = Math.max(maxAbsRpmErr, Math.abs(rpmErr));
        if (!Double.isNaN(headingErr)) {
            sumHeadingErr += headingErr;
            sumAbsHeadingErr += Math.abs(headingErr);
            maxAbsHeadingErr = Math.max(maxAbsHeadingErr, Math.abs(headingErr));
        }
        Ball ball = new Ball();
        ball.row = row;
        ball.dipMin = dipMin;
        ball.loopsBefore = newest - i;
        double sumRpm = 0, sumTarget = 0;
        int n = 0;
        for (int k = i; k >= oldest && row[0] - history[k % HISTORY][0] <= ShotCounter.PRE_DIP_AVERAGE_TIME; k--) {
            double[] h = history[k % HISTORY];
            if (h[11] >= h[10] - ShotCounter.RECOVER_RPM) {
                sumRpm += h[11];
                sumTarget += h[10];
                n++;
            }
        }
        ball.preRpm = sumRpm / n;
        ball.preTarget = sumTarget / n;
        double after = i < newest ? history[(i + 1) % HISTORY][0] : row[0];
        ball.dipTime = (row[0] + after) / 2 - ShotCounter.VELOCITY_LAG;
        ball.dipHeading = historyAt(ball.dipTime, 4, oldest, newest, true);
        ball.dipHeadingErr = historyAt(ball.dipTime, 9, oldest, newest, true);
        ballList.add(ball);
        Log.i("StrafeShoot", String.format(Locale.US, "ball %d: rpm %.0f target %.0f, heading err %.2f deg, dist %.1f",
                balls, row[11], row[10], headingErr, row[13]));
    }

    // Column c of the history at time t, straight line between the loops around it. angle = degrees, wrapped
    private double historyAt(double t, int c, int oldest, int newest, boolean angle) {
        for (int k = newest; k > oldest; k--) {
            double[] a = history[(k - 1) % HISTORY], b = history[k % HISTORY];
            if (a[0] <= t) {
                double span = b[0] - a[0];
                double f = span > 0 ? Math.min(1, (t - a[0]) / span) : 0;
                double d = b[c] - a[c];
                if (angle) {
                    d = Math.IEEEremainder(d, 360);
                }
                return a[c] + f * d;
            }
        }
        return history[oldest % HISTORY][c];
    }

    private static void appendRow(Formatter f, double[] r) {
        f.format("%.3f,%.0f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.2f,%.2f,%.1f,%.1f,%.1f,%.2f,%.2f,%.3f,%.2f,%.0f,%.0f",
                r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8], r[9], r[10], r[11], r[12], r[13], r[14], r[15],
                r[16], r[17], r[18]);
        // Limelight columns, blank when there is no value
        for (int i = 19; i < 25; i++) {
            if (Double.isNaN(r[i])) {
                f.format(",");
            } else {
                f.format(i >= 20 && i <= 23 ? ",%.2f" : ",%.0f", r[i]);
            }
        }
        f.format(",%.2f,%.2f,%.2f,%.3f,%.0f,%.1f,%.1f,%.2f,%.0f", r[25], r[26], r[27], r[28], r[29], r[30], r[31],
                r[32], r[33]);
    }

    // Written when the hold ends and again at stop, so tags pressed after the hold are saved too
    private void save() {
        StringBuilder shotLog = new StringBuilder("ball," + HEADER.replace("\n",
                ",dip_min_rpm,loops_before_count,speed,accel,pre_rpm,pre_target_rpm,pre_rpm_err,dip_time_s,"
                        + "dip_heading_deg,dip_heading_err_deg\n"));
        Formatter shotFormatter = new Formatter(shotLog, Locale.US);
        for (int b = 0; b < ballList.size(); b++) {
            Ball ball = ballList.get(b);
            double[] r = ball.row;
            shotFormatter.format("%d,", b + 1);
            appendRow(shotFormatter, r);
            shotFormatter.format(",%.0f,%d,%.1f,%.1f,%.2f,%.2f,%.2f,%.3f,%.2f,%.2f\n", ball.dipMin, ball.loopsBefore,
                    Math.hypot(r[5], r[6]), Math.hypot(r[30], r[31]), ball.preRpm, ball.preTarget,
                    ball.preRpm - ball.preTarget, ball.dipTime, ball.dipHeading, ball.dipHeadingErr);
        }
        if (balls > 0) {
            shotLog.append(String.format(Locale.US,
                    "# %s, feeds %s, strafe power %.2f, line %.0f: %d balls counted, %d tags; rpm err avg %.2f, "
                            + "avg size %.2f, max %.2f; heading err avg %.3f deg, avg size %.3f, max %.3f\n",
                    testName(), feedZone(), radial() ? WorkingBotButtonMap.RADIAL_POWER : WorkingBotButtonMap.STRAFE_POWER,
                    WorkingBotButtonMap.STRAFE_LINE_DISTANCE, balls, tagCount, sumRpmErr / balls,
                    sumAbsRpmErr / balls, maxAbsRpmErr, sumHeadingErr / balls, sumAbsHeadingErr / balls,
                    maxAbsHeadingErr));
        }
        if (holdPoses > 0) {
            shotLog.append("# Limelight still: ").append(holdSummary()).append('\n');
        }
        // e.g. strafe_ends_blue_1201_153012_shots.csv. Stopped before play = no name, nothing to save
        if (fileBase == null) {
            return;
        }
        ReadWriteFile.writeFile(AppUtil.getInstance().getSettingsFile(fileBase + "_loops.csv"), loopLog.toString());
        ReadWriteFile.writeFile(AppUtil.getInstance().getSettingsFile(fileBase + "_shots.csv"), shotLog.toString());
        ReadWriteFile.writeFile(AppUtil.getInstance().getSettingsFile(fileBase + "_tags.csv"), tagLog.toString());
    }

    @Override
    public void stop() {
        save();
        if (!Double.isNaN(savedStrafePower)) {
            WorkingBotButtonMap.STRAFE_POWER = savedStrafePower;
            WorkingBotButtonMap.STRAFE_LINE_DISTANCE = savedLineDistance;
        }
        super.stop();
    }
}
