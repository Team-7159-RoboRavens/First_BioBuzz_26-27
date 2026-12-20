package org.firstinspires.ftc.teamcode.TeleOp;

import android.util.Log;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.ButtonMaps.Mechanumdrive;
import org.firstinspires.ftc.teamcode.ButtonMaps.WorkingBotButtonMap;
import org.firstinspires.ftc.teamcode.HuskyBallCounter;
import org.firstinspires.ftc.teamcode.HuskyFlowCounter;
import org.firstinspires.ftc.teamcode.MotorPowers;
import org.firstinspires.ftc.teamcode.Robot;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

// Tests HuskyFlowCounter (ball by ball, counted leaving the image bottom) and HuskyBallCounter (count line) side by
// side while driving (field oriented from the Pinpoint heading, no transfer or flywheel). Feed 5 balls in some trials:
// the point is to see a 5th ball.
// Intake balls, tap g1 RB as each really goes in, then g1 B: the count is saved with the real number, the intake runs
// out for OUTTAKE_SECONDS (longer while B is held), then the count starts over. B again during the outtake, or before
// the intake has run since, only outtakes more (no trial saved).
// g1: left stick = drive (forward = the way the robot faced at init or the last back press), right stick x = turn,
// back = make the current facing forward, hold LB = intake, hold X = flower down, RB = one real ball went in,
// B = save trial + outtake (no RB taps = ACTUAL_BALLS real balls), dpad up/down = real balls this trial +/- 1,
// dpad left = the one ball in view is one ball on the floor: fits the field of view (and the roof height once samples
// are 40+ px apart in the image) until the app restarts, logged as HuskyCal to copy into HuskyBallCounter.
// Y = forget those samples, dpad right = zero the count
// Logcat tags: HuskyFrame (one row per loop), HuskyTrial, HuskyCal. Saved on stop to husky_ball_log.csv and
// husky_ball_trials.csv in the FIRST/settings folder
@TeleOp(name = "HuskyBallCountTest", group = "Tuning")
public class HuskyBallCountTest extends LinearOpMode {
    // ---------------- Tuning ----------------
    public static double INTAKE_POWER = WorkingBotButtonMap.INTAKE_POWER;
    public static double OUTTAKE_POWER = WorkingBotButtonMap.REVERSE_INTAKE_POWER;
    // 1 s left balls in the robot (2026-12-19 run 2, B pressed twice)
    public static double OUTTAKE_SECONDS = 2.0;
    // Real balls in a trial with no RB taps
    public static int ACTUAL_BALLS = 4;
    // Stick dead zone, the rest is squared like the teleop
    public static double STICK_DEADZONE = 0.1;
    // false = use whatever algorithm the HuskyLens was left on
    public static boolean SET_COLOR_RECOGNITION = true;
    // ----------------------------------------

    private static final String FRAME_HEADER = "t,trial,outtake,intake,flower,vel_x,vel_y,heading_deg,turn_dps,actual,count,counted_in,taken_back,tracks,"
            + "flow,flow_in,flow_back,flow_wait,flow_balls,blocks,clusters";
    private static final String TRIAL_HEADER = "trial,t,actual,counted,error,counted_in,taken_back,after_outtake,flow,flow_error";
    private static final int MAX_FILE_ROWS = 60000;

    private final StringBuilder frameFile = new StringBuilder();
    private final StringBuilder trialFile = new StringBuilder();
    private int frameRows = 0;

    // One ball size samples: image y, width, height
    private final List<double[]> calSamples = new ArrayList<>();

    @Override
    public void runOpMode() {
        HuskyLens huskyLens = hardwareMap.get(HuskyLens.class, "huskylens");
        Robot robot = new Robot(hardwareMap, 10);
        MotorPowers drive = new MotorPowers();

        boolean knocked = huskyLens.knock();
        if (knocked && SET_COLOR_RECOGNITION) {
            huskyLens.selectAlgorithm(HuskyLens.Algorithm.COLOR_RECOGNITION);
        }
        HuskyBallCounter counter = new HuskyBallCounter();
        // Ball by ball, counted where balls leave the bottom of the image. Both run, the trial rows have both
        HuskyFlowCounter flow = new HuskyFlowCounter();

        telemetry.addLine(knocked ? "HuskyLens OK" : "HUSKYLENS NOT ANSWERING - check the I2C cable and config name");
        telemetry.addLine("Sticks drive field oriented (back = this way is forward), hold LB intake, hold X flower down, RB real ball in, B save trial + outtake");
        telemetry.addLine("dpad up/down real balls, dpad left one-ball size sample, Y clear samples, dpad right zero count");
        telemetry.update();
        waitForStart();

        frameFile.append(FRAME_HEADER).append('\n');
        trialFile.append(TRIAL_HEADER).append('\n');
        Log.i("HuskyFrame", FRAME_HEADER);
        Log.i("HuskyCal", String.format(Locale.US, "start roof %.2f in, fov %.1f deg, ball %.2f in, line y %.0f flow %s",
                HuskyBallCounter.ROOF_HEIGHT, HuskyBallCounter.HFOV_DEG, HuskyBallCounter.BALL_DIAMETER,
                HuskyBallCounter.COUNT_LINE_Y, HuskyBallCounter.FLOW_DOWN ? "down" : "up"));

        ElapsedTime clock = new ElapsedTime();
        int trial = 1;
        // Real balls this trial from RB taps and the dpad
        int actual = 0;
        double outtakeUntil = -1;
        // This outtake saves the trial when it ends (not an extra outtake), and the intake ran this trial
        boolean trialPending = false, intakeRan = false;
        int savedCount = 0, savedFlow = 0, flowRight = 0, flowTrials = 0, flowAbsErr = 0;
        String lastTrial = "none yet";
        int right = 0, trials = 0, absErrSum = 0;
        boolean lastRB = false, lastLeft = false, lastY = false, lastB = false, lastUp = false, lastDown = false,
                lastRight = false, lastBack = false;
        robot.setFlowerState(0);
        StringBuilder row = new StringBuilder();

        while (opModeIsActive()) {
            double t = clock.seconds();
            boolean outtaking = outtakeUntil >= 0;
            if (outtaking && t >= outtakeUntil && !gamepad1.b && !trialPending) {
                outtakeUntil = -1;
                outtaking = false;
            } else if (outtaking && t >= outtakeUntil && !gamepad1.b) {
                // Balls that went back over the line during the outtake came off the count
                String line = String.format(Locale.US, "%d,%.3f,%d,%d,%d,%d,%d,%d,%d,%d", trial, t, actual, savedCount,
                        savedCount - actual, counter.getCountedIn(), counter.getTakenBack(), counter.getCount(),
                        savedFlow, savedFlow - actual);
                trialFile.append(line).append('\n');
                Log.i("HuskyTrial", TRIAL_HEADER + " = " + line);
                lastTrial += String.format(Locale.US, ", %d left after outtake", counter.getCount());
                counter.reset();
                flow.reset();
                trial++;
                actual = 0;
                trialPending = false;
                intakeRan = false;
                outtakeUntil = -1;
                outtaking = false;
            }
            double intakePower = outtaking ? OUTTAKE_POWER : gamepad1.left_bumper ? INTAKE_POWER : 0;
            robot.setIntakePower(intakePower);
            if (intakePower > 0) {
                intakeRan = true;
            }
            robot.setFlowerState(gamepad1.x ? 1 : 0);
            robot.pinpointUpdate();
            if (gamepad1.back && !lastBack) {
                robot.resetIMU();
            }
            lastBack = gamepad1.back;
            Mechanumdrive.fieldOrientedDrive(stick(-gamepad1.left_stick_y), stick(gamepad1.left_stick_x),
                    stick(gamepad1.right_stick_x), Math.PI / 2 + robot.pinpointAngle(), drive);
            robot.setPowers(drive);

            HuskyLens.Block[] blocks = huskyLens.blocks();
            counter.update(blocks, t, outtaking);
            double velX = robot.getPinpointVelX() / 25.4, velY = robot.getPinpointVelY() / 25.4;
            flow.update(blocks, t, outtaking ? -1 : intakePower > 0 ? 1 : 0, Math.hypot(velX, velY));

            boolean rb = gamepad1.right_bumper, y = gamepad1.y, b = gamepad1.b;
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down, left = gamepad1.dpad_left,
                    dpadRight = gamepad1.dpad_right;
            if (rb && !lastRB && !outtaking) {
                actual++;
            }
            if (b && !lastB && (outtaking || !intakeRan)) {
                // Extra outtake: balls still in the robot
                outtakeUntil = Math.max(outtakeUntil, t + OUTTAKE_SECONDS);
            } else if (b && !lastB) {
                if (actual == 0) {
                    actual = ACTUAL_BALLS;
                }
                savedCount = counter.getCount();
                savedFlow = flow.getCount();
                flowTrials++;
                flowAbsErr += Math.abs(savedFlow - actual);
                if (savedFlow == actual) {
                    flowRight++;
                }
                int err = savedCount - actual;
                trials++;
                absErrSum += Math.abs(err);
                if (err == 0) {
                    right++;
                }
                lastTrial = String.format(Locale.US, "#%d counted %d of %d (%+d), flow %d (%+d)", trial, savedCount,
                        actual, err, savedFlow, savedFlow - actual);
                outtakeUntil = t + OUTTAKE_SECONDS;
                trialPending = true;
            }
            if (up && !lastUp) {
                actual++;
            }
            if (down && !lastDown) {
                actual = Math.max(0, actual - 1);
            }
            if (left && !lastLeft) {
                addCalSample(counter.getClusters());
            }
            if (y && !lastY) {
                calSamples.clear();
                Log.i("HuskyCal", "samples cleared");
            }
            if (dpadRight && !lastRight && !outtaking) {
                counter.reset();
                flow.reset();
                actual = 0;
            }
            lastRB = rb;
            lastLeft = left;
            lastRight = dpadRight;
            lastY = y;
            lastB = b;
            lastUp = up;
            lastDown = down;

            row.setLength(0);
            // Robot speed (Pinpoint, in/s) and heading, to tell balls the intake moves from balls the driving moves
            // actual = RB taps so far (when each real ball went in)
            row.append(String.format(Locale.US, "%.3f,%d,%d,%.2f,%d,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,",
                    t, trial, outtaking ? 1 : 0, intakePower, gamepad1.x ? 1 : 0, velX, velY,
                    Math.toDegrees(robot.pinpointAngle()), Math.toDegrees(robot.getPinpointHeadingVelocity()), actual,
                    counter.getCount(), counter.getCountedIn(), counter.getTakenBack(), counter.getTrackCount(),
                    flow.getCount(), flow.getCountedIn(), flow.getTakenBack(), flow.getWaiting(),
                    flow.getBallsInView()));
            // Blocks and clusters as id:left:top:width:height separated by spaces
            for (HuskyLens.Block blk : blocks) {
                row.append(blk.id).append(':').append(blk.left).append(':').append(blk.top).append(':')
                        .append(blk.width).append(':').append(blk.height).append(' ');
            }
            row.append(',');
            for (HuskyBallCounter.Cluster c : counter.getClusters()) {
                row.append(c.trackId).append(':').append(c.box.left).append(':').append(c.box.top).append(':')
                        .append(c.box.width).append(':').append(c.box.height).append('=').append(c.balls).append(' ');
            }
            Log.i("HuskyFrame", row.toString());
            if (frameRows < MAX_FILE_ROWS) {
                frameFile.append(row).append('\n');
                frameRows++;
            }

            telemetry.addData("Trial", "#%d %s, real balls %d (RB)", trial, outtaking ? "OUTTAKING (hold B for more)"
                    : gamepad1.left_bumper ? "intaking" : "intake off", actual);
            telemetry.addData("FLOW COUNT", "%d (in %d, back %d, waiting %d, %d balls in view)", flow.getCount(),
                    flow.getCountedIn(), flow.getTakenBack(), flow.getWaiting(), flow.getBallsInView());
            telemetry.addData("Line count", "%d (in %d, taken back %d)", counter.getCount(), counter.getCountedIn(),
                    counter.getTakenBack());
            telemetry.addData("Last trial", lastTrial);
            telemetry.addData("Heading", "%.1f deg (g1 back = make this forward)", Math.toDegrees(robot.pinpointAngle()));
            telemetry.addData("Score", "flow %d of %d right, mean miss %.2f; line %d right, mean miss %.2f", flowRight,
                    flowTrials, flowTrials > 0 ? (double) flowAbsErr / flowTrials : 0.0, right,
                    trials > 0 ? (double) absErrSum / trials : 0.0);
            telemetry.addData("Blocks / clusters / tracks", "%d / %d / %d", blocks.length,
                    counter.getClusters().size(), counter.getTrackCount());
            for (HuskyBallCounter.Cluster c : counter.getClusters()) {
                telemetry.addData("  #" + c.trackId, "y %.0f  %dx%d  ball %.0f  cols %.2f rows %.2f = %d",
                        c.box.cy(), c.box.width, c.box.height, c.ballPx, c.cols, c.rows, c.balls);
            }
            telemetry.addData("Camera", "roof %.2f in, fov %.1f deg (%d samples), line y %.0f",
                    HuskyBallCounter.ROOF_HEIGHT, HuskyBallCounter.HFOV_DEG, calSamples.size(),
                    HuskyBallCounter.COUNT_LINE_Y);
            telemetry.addData("One ball", "%.0f px wide at the top, %.0f at the line, %.0f at the bottom",
                    HuskyBallCounter.ballPxAt(0), HuskyBallCounter.ballPxAt(HuskyBallCounter.COUNT_LINE_Y),
                    HuskyBallCounter.ballPxAt(HuskyBallCounter.IMAGE_HEIGHT));
            telemetry.update();
        }

        robot.setIntakePower(0);
        robot.setPowers(new MotorPowers());
        File frames = AppUtil.getInstance().getSettingsFile("husky_ball_log.csv");
        ReadWriteFile.writeFile(frames, frameFile.toString());
        File trialsOut = AppUtil.getInstance().getSettingsFile("husky_ball_trials.csv");
        ReadWriteFile.writeFile(trialsOut, trialFile.toString());
        Log.i("HuskyTrial", String.format(Locale.US, "%d of %d right, saved %d rows to %s", right, trials, frameRows,
                frames.getAbsolutePath()));
    }

    // Dead zone, then squared, sign kept
    private static double stick(double v) {
        double d = Math.max(0, Math.abs(v) - STICK_DEADZONE) / (1 - STICK_DEADZONE);
        return Math.copySign(d * d, v);
    }

    // The only cluster in view is one ball on the floor: fits the field of view, and the roof height when the samples
    // cover enough of the image, to their widths and heights
    private void addCalSample(List<HuskyBallCounter.Cluster> clusters) {
        if (clusters.size() != 1) {
            Log.w("HuskyCal", "need exactly one cluster in view, saw " + clusters.size());
            return;
        }
        HuskyBallCounter.Box box = clusters.get(0).box;
        calSamples.add(new double[]{box.cy(), box.width, box.height});
        double minY = 1e9, maxY = -1e9;
        for (double[] s : calSamples) {
            minY = Math.min(minY, s[0]);
            maxY = Math.max(maxY, s[0]);
        }
        boolean fitRoof = maxY - minY >= 40;
        double roof0 = HuskyBallCounter.ROOF_HEIGHT;
        double bestErr = Double.POSITIVE_INFINITY, bestFov = HuskyBallCounter.HFOV_DEG, bestRoof = roof0;
        for (double roof = fitRoof ? 6 : roof0; roof <= (fitRoof ? 16 : roof0) + 1e-9; roof += 0.1) {
            for (double fov = 30; fov <= 120; fov += 0.5) {
                HuskyBallCounter.ROOF_HEIGHT = roof;
                HuskyBallCounter.HFOV_DEG = fov;
                double err = 0;
                for (double[] s : calSamples) {
                    double w = HuskyBallCounter.ballPxAt(s[0]) - s[1];
                    double h = HuskyBallCounter.ballHeightPxAt(s[0]) - s[2];
                    err += w * w + h * h;
                }
                if (err < bestErr) {
                    bestErr = err;
                    bestFov = fov;
                    bestRoof = roof;
                }
            }
        }
        HuskyBallCounter.ROOF_HEIGHT = bestRoof;
        HuskyBallCounter.HFOV_DEG = bestFov;
        Log.i("HuskyCal", String.format(Locale.US, "sample y %.0f w %d h %d -> fov %.1f deg, roof %.1f in%s, "
                        + "rms miss %.1f px (%d samples)", box.cy(), box.width, box.height, bestFov, bestRoof,
                fitRoof ? "" : " (kept, samples too close)", Math.sqrt(bestErr / (2 * calSamples.size())),
                calSamples.size()));
    }
}
