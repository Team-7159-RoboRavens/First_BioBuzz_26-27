package org.firstinspires.ftc.teamcode.TeleOp;

import android.util.Log;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.ButtonMaps.WorkingBotButtonMap;
import org.firstinspires.ftc.teamcode.HuskyBallCounter;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

// Tests HuskyBallCounter. Only the intake runs (no drive, transfer or flywheel), from play to stop.
// Feed ACTUAL_BALLS balls in, then g1 A: the count is saved with the real number, the intake runs out for
// OUTTAKE_SECONDS, then the count starts over and the intake runs in again.
// g1: A = save trial + outtake, dpad up/down = real balls this trial, X = the one ball in view is one ball on the floor:
// fits the field of view (and the roof height once samples are 40+ px apart in the image) until the app restarts,
// logged as HuskyCal to copy into HuskyBallCounter. Y = forget those samples, B = zero the count
// Logcat tags: HuskyFrame (one row per loop), HuskyTrial, HuskyCal. Saved on stop to husky_ball_log.csv and
// husky_ball_trials.csv in the FIRST/settings folder
@TeleOp(name = "HuskyBallCountTest", group = "Tuning")
public class HuskyBallCountTest extends LinearOpMode {
    // ---------------- Tuning ----------------
    public static double INTAKE_POWER = WorkingBotButtonMap.INTAKE_POWER;
    public static double OUTTAKE_POWER = WorkingBotButtonMap.REVERSE_INTAKE_POWER;
    public static double OUTTAKE_SECONDS = 1.0;
    // Balls really fed in each trial
    public static int ACTUAL_BALLS = 4;
    // false = use whatever algorithm the HuskyLens was left on
    public static boolean SET_COLOR_RECOGNITION = true;
    // ----------------------------------------

    private static final String FRAME_HEADER = "t,trial,outtake,count,counted_in,taken_back,tracks,blocks,clusters";
    private static final String TRIAL_HEADER = "trial,t,actual,counted,error,counted_in,taken_back,after_outtake";
    private static final int MAX_FILE_ROWS = 60000;

    private final StringBuilder frameFile = new StringBuilder();
    private final StringBuilder trialFile = new StringBuilder();
    private int frameRows = 0;

    // One ball size samples: image y, width, height
    private final List<double[]> calSamples = new ArrayList<>();

    @Override
    public void runOpMode() {
        HuskyLens huskyLens = hardwareMap.get(HuskyLens.class, "huskylens");
        // Same as Robot id 10
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        intake.setDirection(DcMotor.Direction.REVERSE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        boolean knocked = huskyLens.knock();
        if (knocked && SET_COLOR_RECOGNITION) {
            huskyLens.selectAlgorithm(HuskyLens.Algorithm.COLOR_RECOGNITION);
        }
        HuskyBallCounter counter = new HuskyBallCounter();

        telemetry.addLine(knocked ? "HuskyLens OK" : "HUSKYLENS NOT ANSWERING - check the I2C cable and config name");
        telemetry.addLine("Only the intake runs from play. Feed the balls, then A to save the trial and outtake");
        telemetry.addLine("dpad up/down real balls, X one-ball size sample, Y clear samples, B zero count");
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
        int actual = ACTUAL_BALLS;
        double outtakeUntil = -1;
        int savedCount = 0;
        String lastTrial = "none yet";
        int right = 0, trials = 0, absErrSum = 0;
        boolean lastA = false, lastX = false, lastY = false, lastB = false, lastUp = false, lastDown = false;
        StringBuilder row = new StringBuilder();

        while (opModeIsActive()) {
            double t = clock.seconds();
            boolean outtaking = outtakeUntil >= 0;
            if (outtaking && t >= outtakeUntil) {
                // Balls that went back over the line during the outtake came off the count
                String line = String.format(Locale.US, "%d,%.3f,%d,%d,%d,%d,%d,%d", trial, t, actual, savedCount,
                        savedCount - actual, counter.getCountedIn(), counter.getTakenBack(), counter.getCount());
                trialFile.append(line).append('\n');
                Log.i("HuskyTrial", TRIAL_HEADER + " = " + line);
                lastTrial += String.format(Locale.US, ", %d left after outtake", counter.getCount());
                counter.reset();
                trial++;
                outtakeUntil = -1;
                outtaking = false;
            }
            intake.setPower(outtaking ? OUTTAKE_POWER : INTAKE_POWER);

            HuskyLens.Block[] blocks = huskyLens.blocks();
            counter.update(blocks, t, outtaking);

            boolean a = gamepad1.a, x = gamepad1.x, y = gamepad1.y, b = gamepad1.b;
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            if (a && !lastA && !outtaking) {
                savedCount = counter.getCount();
                int err = savedCount - actual;
                trials++;
                absErrSum += Math.abs(err);
                if (err == 0) {
                    right++;
                }
                lastTrial = String.format(Locale.US, "#%d counted %d of %d (%+d)", trial, savedCount, actual, err);
                outtakeUntil = t + OUTTAKE_SECONDS;
            }
            if (up && !lastUp) {
                actual++;
            }
            if (down && !lastDown) {
                actual = Math.max(0, actual - 1);
            }
            if (x && !lastX) {
                addCalSample(counter.getClusters());
            }
            if (y && !lastY) {
                calSamples.clear();
                Log.i("HuskyCal", "samples cleared");
            }
            if (b && !lastB && !outtaking) {
                counter.reset();
            }
            lastA = a;
            lastX = x;
            lastY = y;
            lastB = b;
            lastUp = up;
            lastDown = down;

            row.setLength(0);
            row.append(String.format(Locale.US, "%.3f,%d,%d,%d,%d,%d,%d,", t, trial, outtaking ? 1 : 0,
                    counter.getCount(), counter.getCountedIn(), counter.getTakenBack(), counter.getTrackCount()));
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

            telemetry.addData("Trial", "#%d %s, real balls %d", trial, outtaking ? "OUTTAKING" : "intaking", actual);
            telemetry.addData("COUNT", "%d (in %d, taken back %d)", counter.getCount(), counter.getCountedIn(),
                    counter.getTakenBack());
            telemetry.addData("Last trial", lastTrial);
            telemetry.addData("Score", "%d of %d right, mean miss %.2f", right, trials,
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

        intake.setPower(0);
        File frames = AppUtil.getInstance().getSettingsFile("husky_ball_log.csv");
        ReadWriteFile.writeFile(frames, frameFile.toString());
        File trialsOut = AppUtil.getInstance().getSettingsFile("husky_ball_trials.csv");
        ReadWriteFile.writeFile(trialsOut, trialFile.toString());
        Log.i("HuskyTrial", String.format(Locale.US, "%d of %d right, saved %d rows to %s", right, trials, frameRows,
                frames.getAbsolutePath()));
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
