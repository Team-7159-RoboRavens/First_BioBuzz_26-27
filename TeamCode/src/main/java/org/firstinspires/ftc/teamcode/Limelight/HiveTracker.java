package org.firstinspires.ftc.teamcode.Limelight;

import android.util.Log;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

// Saves the last state read for each CELL of our HIVE, so the autos only read the Limelight a few times a second
public class HiveTracker {
    // Same numbers as friendlyUp()
    public static final int UNKNOWN = calculatePosition.STATE_NONE;
    public static final int MOVING = calculatePosition.STATE_MOVING;
    public static final int DOWN = calculatePosition.STATE_DOWN;
    public static final int UP = calculatePosition.STATE_UP;

    // Seconds between Limelight reads, check() reads right away
    public static double CHECK_INTERVAL = 0.25;
    // A new CELL state has to be read this many frames in a row before it is saved, so one bad frame can't flip it
    public static int STABLE_READS = 2;
    // The watched CELL counts as down after this many Limelight results in a row without its tags (a down CELL's tags
    // can't be seen). Results come at most POLL_RATE_HZ (20) a second
    public static int MISSING_READS_FOR_DOWN = 10;

    private final Limelight limelight;
    private final calculatePosition tags;
    private final ElapsedTime timer = new ElapsedTime();
    private double lastCheck = -1e9;

    // Index 0 is the CELL at Pedro y < 72, 1 is the CELL at y > 72
    private final int[] saved = {UNKNOWN, UNKNOWN};
    private final double[] savedTime = {-1, -1};
    private final int[] pending = {UNKNOWN, UNKNOWN};
    private final int[] pendingCount = {0, 0};
    // CELL the robot is aimed at (-1 = none) and its results in a row without its tags
    private int watchedCell = -1;
    private final int[] missingCount = {0, 0};

    // While true every loop reads the Limelight and each new frame is also solved for the robot pose
    private boolean trackPose = false;
    private boolean newPoseFrame = false;
    private Pose framePose = null;

    public HiveTracker(HardwareMap hardwareMap, boolean red) {
        limelight = new Limelight(hardwareMap);
        limelight.useAprilTagPipeline();
        tags = red ? new LimelightRed(limelight, null) : new LimelightBlue(limelight, null);
    }

    // Call every loop, only reads the Limelight every CHECK_INTERVAL unless the pose is tracked
    public void update() {
        if (trackPose || watchedCell >= 0 || timer.seconds() - lastCheck >= CHECK_INTERVAL) {
            check();
        }
    }

    // Robot is aimed at the CELL on this side (Pedro y), so not seeing its tags means it is down. NaN = not aimed.
    // While set the Limelight is read every loop
    public void setWatchedCell(double pedroY) {
        int cell = Double.isNaN(pedroY) ? -1 : (pedroY > 72 ? 1 : 0);
        if (cell != watchedCell) {
            watchedCell = cell;
            missingCount[0] = missingCount[1] = 0;
        }
    }

    // Turn on to get a robot pose from every new frame (takePoseFrame / getFramePose), off again to save loop time
    public void setTrackPose(boolean on) {
        trackPose = on;
        newPoseFrame = false;
        framePose = null;
    }

    // True once for each new frame read while the pose is tracked
    public boolean takePoseFrame() {
        boolean fresh = newPoseFrame;
        newPoseFrame = false;
        return fresh;
    }

    // Pedro pose from the last tracked frame, null if its tags didn't give one (not in view, bad fit)
    public Pose getFramePose() {
        return framePose;
    }

    // Reads the Limelight now, call right before deciding where to go
    public void check() {
        lastCheck = timer.seconds();
        limelight.update();
        int results = limelight.takeNewResults();
        if (!limelight.isNewFrame()) {
            // New results without any tags
            if (results > 0 && watchedCell >= 0) {
                countMissing(watchedCell, results);
            }
            return;
        }
        tags.updateTagPosition();
        read(0, tags.friendlyCellState(false));
        read(1, tags.friendlyCellState(true));
        if (trackPose) {
            framePose = tags.getPedroPose();
            newPoseFrame = true;
        }
    }

    private void read(int cell, int state) {
        // Tags not in view, keep what was saved
        if (state == UNKNOWN) {
            pendingCount[cell] = 0;
            if (cell == watchedCell) {
                countMissing(cell, 1);
            }
            return;
        }
        missingCount[cell] = 0;
        if (state == pending[cell]) {
            pendingCount[cell]++;
        } else {
            pending[cell] = state;
            pendingCount[cell] = 1;
        }
        if (pendingCount[cell] >= STABLE_READS) {
            saved[cell] = state;
            savedTime[cell] = timer.seconds();
        }
    }

    private void countMissing(int cell, int results) {
        missingCount[cell] += results;
        if (missingCount[cell] >= MISSING_READS_FOR_DOWN && saved[cell] != DOWN) {
            saved[cell] = DOWN;
            savedTime[cell] = timer.seconds();
            Log.i("HiveTracker", "CELL " + cell + " tags not seen for " + missingCount[cell] + " results, counted as down");
        }
    }

    // Saved state of the CELL on this side of the field center (Pedro y), UNKNOWN until its tags have been seen
    public int getState(double pedroY) {
        return saved[pedroY > 72 ? 1 : 0];
    }

    // Counts the CELL on this side as down until it is read up again (STABLE_READS frames)
    public void assumeDown(double pedroY) {
        int cell = pedroY > 72 ? 1 : 0;
        saved[cell] = DOWN;
        savedTime[cell] = timer.seconds();
        pending[cell] = UNKNOWN;
        pendingCount[cell] = 0;
        Log.i("HiveTracker", "CELL " + cell + " not seen lately, assumed down");
    }

    public boolean isUp(double pedroY) {
        return getState(pedroY) == UP;
    }

    // Seconds since the state of this CELL was last read, infinite if never
    public double secondsSinceSeen(double pedroY) {
        double t = savedTime[pedroY > 72 ? 1 : 0];
        return t < 0 ? Double.POSITIVE_INFINITY : timer.seconds() - t;
    }

    public static String name(int state) {
        switch (state) {
            case MOVING: return "moving";
            case DOWN: return "down";
            case UP: return "up";
            default: return "unknown";
        }
    }

    public void stop() {
        limelight.stop();
    }
}
