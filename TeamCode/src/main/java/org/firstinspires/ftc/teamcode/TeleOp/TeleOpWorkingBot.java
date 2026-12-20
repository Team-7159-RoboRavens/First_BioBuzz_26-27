package org.firstinspires.ftc.teamcode.TeleOp;


import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.ButtonMaps.CaydenButtonMap;
import org.firstinspires.ftc.teamcode.ButtonMaps.ParkButtonMap;
import org.firstinspires.ftc.teamcode.ButtonMaps.WorkingBotButtonMap;
import org.firstinspires.ftc.teamcode.Localization.KalmanPositionFilter;
import org.firstinspires.ftc.teamcode.Shooter.ShotCalculator;
import org.firstinspires.ftc.teamcode.MotorPowers;
import org.firstinspires.ftc.teamcode.Robot;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.io.File;
import java.io.FileOutputStream;
import java.nio.charset.StandardCharsets;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;
import java.util.Formatter;
import java.util.List;
import java.util.Locale;

// TeleOpWorkingBotBlue / TeleOpWorkingBotRed pick the alliance
public abstract class TeleOpWorkingBot extends OpMode{

    VoltageSensor controlHubVoltageSensor;
    public Robot robot;
    WorkingBotButtonMap bm;
    private ElapsedTime lastFrameTime = new ElapsedTime();

    public double averageFrameTime = 0;
    private long frameCount;
    // Limelight ll;

    MotorPowers mp;
    double[] vals;

    // Log: a row every LOG_EVERY loops (about 10 per second), saved to <OpMode>_<MMdd_HHmmss>_log.csv
    // New rows and tags are added to the files every SAVE_SECONDS on a background thread, so a run that ends
    // without stop() (lost connection, app restart) keeps all but the last few seconds
    public static double SAVE_SECONDS = 10;
    private final ElapsedTime saveTimer = new ElapsedTime();
    private int savedLogChars = 0, savedTagChars = 0;
    private ExecutorService saver;
    private static final int LOG_EVERY = 5;
    private static final int MAX_LOG_ROWS = 6000;
    private final StringBuilder log = new StringBuilder();
    // Writes rows straight into log, no new Formatter or String per row
    private final Formatter logFormatter = new Formatter(log, Locale.US);
    private final ElapsedTime matchTime = new ElapsedTime();
    private boolean clockStarted = false;
    // Start of this run's file names, set on the first loop
    private String fileBase = null;
    private int logRows = 0;
    private double lastVoltage = 0;
    private double maxLoopMs = 0;
    // Slowest button map / output time since the last log row, ms, and the button map's own parts
    private double maxButtonMapMs = 0, maxOutputMs = 0;
    private final double[] sectionMs = new double[6];
    private final int[] limelightRow = new int[4];
    private final double[] counterRejects = new double[3];
    private final double[] limelightError = new double[4];
    // Battery reads for the flywheel's voltage compensation, telemetry and the log
    // Each read is its own hub command (a few ms). 2026-12-09: a feed sags the battery ~1 V, but a PC sim of 0.1 s
    // reads changed the RPM at the next feed by under 0.2 RPM rms (within noise), so kept at 0.5
    public static double VOLTAGE_READ_SECONDS = 0.5;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private boolean haveVoltage = false;

    // Which HIVE to aim at and which wall is the park wall
    protected abstract boolean isRed();

    // ShootTest uses its own button map. The plain teleop gets auto park (ParkButtonMap)
    protected WorkingBotButtonMap createButtonMap() {
        return new ParkButtonMap(this, robot, isRed());
    }

    // ---------------- End of match (auto park on) ----------------
    // All motors at 0 power and braking, the transfer and intake stopped, from this many seconds before the end of
    // teleop (CaydenButtonMap.MATCH_SECONDS after start) for END_STOP_SECONDS
    public static double END_STOP_EARLY = 0.3;
    public static double END_STOP_SECONDS = 1.0;
    private long startNanos = 0;
    private boolean endStopped = false, endStopDone = false;
    private boolean initRightLast = false, initLeftLast = false;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, 10);
        bm = createButtonMap();
        bm.debugTelemetry = !isMatch();
        // Shot tags on g2's dpad + x / y / b / a, not in matches. The strafe tests do their own. Cayden teleop: none,
        // g2's dpad drives there
        bm.tagShots = !isMatch() && !(this instanceof StrafeShootTest) && !(this instanceof CaydenTeleOp);
        // The strafe tests always start in the corner
        bm.startPoseChoice = !(this instanceof StrafeShootTest);
        controlHubVoltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        // Heading hold, see InputHandling
        robot.inputHandlingEnabled = true;
    }

    // Start pose choice (b on g1 / g2), Limelight check and init warnings, until play
    @Override
    public void init_loop() {
        bm.initLoop();
        if (bm instanceof CaydenButtonMap) {
            // Dpad right (g1 or g2) = auto park on, dpad left = off (the default)
            CaydenButtonMap park = (CaydenButtonMap) bm;
            boolean right = gamepad1.dpad_right || gamepad2.dpad_right;
            boolean left = gamepad1.dpad_left || gamepad2.dpad_left;
            if (right && !initRightLast) park.setAutoPark(true);
            if (left && !initLeftLast) park.setAutoPark(false);
            initRightLast = right;
            initLeftLast = left;
            telemetry.addData("Auto park", park.isAutoParkOn()
                    ? "ON, left spot (g2 b switches in the match), dpad left = off" : "off, dpad right = on");
        }
    }

    @Override
    public void start() {
        startNanos = System.nanoTime();
        bm.onStart();
    }

    // Seconds since start
    protected double secondsSinceStart() {
        return startNanos == 0 ? 0 : (System.nanoTime() - startNanos) / 1e9;
    }

    // True while the end of match stop holds everything still. Starts it and ends it
    private boolean endOfMatchStop() {
        if (!(bm instanceof CaydenButtonMap) || !((CaydenButtonMap) bm).isAutoParkOn()) {
            return false;
        }
        double from = CaydenButtonMap.MATCH_SECONDS - END_STOP_EARLY;
        double t = secondsSinceStart();
        if (t >= from && t < from + END_STOP_SECONDS) {
            if (!endStopped) {
                endStopped = true;
                robot.endMatchStop();
            }
            telemetry.addLine("END OF MATCH: all motors stopped");
            return true;
        }
        if (endStopped && !endStopDone) {
            endStopDone = true;
            robot.endMatchStopDone();
        }
        return false;
    }

    @Override
    public void loop() {
        long loopStartNanos = System.nanoTime();
        // One clock for teleop_log.csv and teleop_tags.csv, from the first loop
        if (!clockStarted) {
            matchTime.reset();
            clockStarted = true;
            // Own file names per run (op mode name + start time), so several runs in a row can be pulled at once
            fileBase = getClass().getSimpleName() + "_"
                    + new java.text.SimpleDateFormat("MMdd_HHmmss", Locale.US).format(new java.util.Date());
            saveTimer.reset();
        }
        // Match teleops keep no log, so they never save
        if (isLogging() && saveTimer.seconds() > SAVE_SECONDS) {
            saveTimer.reset();
            saveNew();
        }
        bm.setLogClock(matchTime.seconds());
        if (bm instanceof CaydenButtonMap) {
            ((CaydenButtonMap) bm).setMatchSeconds(secondsSinceStart());
        }
        if (endOfMatchStop()) {
            lastLoopEndNanos = System.nanoTime();
            return;
        }
        if (lastLoopEndNanos != 0) {
            // Time the SDK spent between our loops (telemetry, gamepads, its own hub traffic)
            timeMax(T_SDK, loopStartNanos - lastLoopEndNanos);
        }
        // Index loop, a for-each makes a new iterator every loop
        List<LynxModule> hubs = robot.hubs;
        for (int i = 0; i < hubs.size(); i++) {
            hubs.get(i).clearBulkCache();
        }
        long startNanos = System.nanoTime();
        MotorPowers raw = bm.getPowers();
        long buttonMapNanos = System.nanoTime();
        mp = robot.tuneMotorPowers(raw);
        long tuneNanos = System.nanoTime();
        robot.setPowers(mp);
        long driveNanos = System.nanoTime();
        vals = bm.getState();
        robot.setShootRPMRamped(vals[0]);
        long flywheelNanos = System.nanoTime();
        robot.setIntakePower(vals[1]);
        long intakeNanos = System.nanoTime();
        robot.setShootFeedPower(vals[2]);
        robot.setFlowerState(vals[3]);
        long servoNanos = System.nanoTime();
        maxButtonMapMs = Math.max(maxButtonMapMs, (buttonMapNanos - startNanos) / 1e6);
        maxOutputMs = Math.max(maxOutputMs, (servoNanos - tuneNanos) / 1e6);
        timeMax(T_TUNE, tuneNanos - buttonMapNanos);
        timeMax(T_DRIVE, driveNanos - tuneNanos);
        timeMax(T_FLYWHEEL, flywheelNanos - driveNanos);
        timeMax(T_INTAKE, intakeNanos - flywheelNanos);
        timeMax(T_SERVO, servoNanos - intakeNanos);
        restStartNanos = servoNanos;
        loopBodyStartNanos = loopStartNanos;

        double loopMs = lastFrameTime.milliseconds();
        averageFrameTime = averageFrameTime * frameCount + loopMs;
        averageFrameTime /= frameCount + 1;
        lastFrameTime.reset();
        frameCount ++;
        if (loopMs > maxLoopMs) maxLoopMs = loopMs;
        // Bulk cached, read once for the log and telemetry
        double shootRPM = robot.getShootRPM();
        // The flywheel's voltage compensation needs this even without the log
        readVoltageIfDue();
        if (frameCount % LOG_EVERY == 0) {
            if (isLogging()) {
                logSample(shootRPM);
            }
        }
        TeleOpData.frameTime = averageFrameTime;
        telemetry.addData("Voltage", "%.2f V, flywheel scale %.3f", lastVoltage, robot.getShooterVoltageScale());
        if (!isMatch()) {
            telemetry.addData("Loop", "avg %.1f ms, max %.1f ms", averageFrameTime, maxLoopMs);
            telemetry.addData("Motors", "shoot motor target(%.2f), actual(%.2f)", vals[0], shootRPM);
            telemetry.addData("Motors", "left front(%.2f), right front(%.2f)", mp.lf, mp.rf);
            telemetry.addData("Motors", "left back(%.2f), right back(%.2f)", mp.lb, mp.rb);
            telemetry.addData("Heading hold", "enabled(%b) locked(%b)", robot.inputHandlingEnabled, robot.isHeadingLocked());
        }
        if (robot.intakeJamGuard != null) {
            telemetry.addData("Intake", "%.1f A, jams cleared %d%s%s", robot.intakeJamGuard.getCurrent(),
                    robot.intakeJamGuard.getJams(), robot.intakeJamGuard.isReversing() ? ", REVERSING" : "",
                    robot.intakeJamGuard.gaveUp() ? ", gave up (full?)" : "");
        }
        long endNanos = System.nanoTime();
        timeMax(T_REST, endNanos - restStartNanos);
        timeMax(T_INSIDE, endNanos - loopBodyStartNanos);
        lastLoopEndNanos = endNanos;
    }

    // Slowest time since the last log row in each part of loop(), ms. T_SDK is between loops (outside our code)
    private static final int T_TUNE = 0, T_DRIVE = 1, T_FLYWHEEL = 2, T_INTAKE = 3, T_SERVO = 4, T_REST = 5,
            T_INSIDE = 6, T_SDK = 7;
    private final double[] partMaxMs = new double[8];
    private long lastLoopEndNanos = 0, restStartNanos = 0, loopBodyStartNanos = 0;

    private void timeMax(int part, long nanos) {
        partMaxMs[part] = Math.max(partMaxMs[part], nanos / 1e6);
    }

    // Battery voltage for the flywheel and telemetry, every VOLTAGE_READ_SECONDS (each read is its own hub command)
    private void readVoltageIfDue() {
        if (!haveVoltage || voltageTimer.seconds() >= VOLTAGE_READ_SECONDS) {
            lastVoltage = controlHubVoltageSensor.getVoltage();
            voltageTimer.reset();
            haveVoltage = true;
            robot.setShooterVoltage(lastVoltage);
        }
    }

    // True for TeleOpMatchBlue / Red: no teleop_log.csv and only the telemetry a driver needs
    protected boolean isMatch() {
        return false;
    }

    // False = no teleop_log.csv, saves building the rows
    protected boolean isLogging() {
        return !isMatch();
    }

    // One CSV row, kept in memory, added to the file every SAVE_SECONDS and in stop()
    private void logSample(double shootRPM) {
        if (logRows >= MAX_LOG_ROWS) {
            return;
        }
        if (logRows == 0) {
            // x, y, heading = filtered pose (Pedro inches, deg). aim_err = shot heading minus robot heading, deg, blank
            // without a shot. ll_result 0 no pose, 1 used, 2 rejected, 3 reset. The _ms columns are the slowest time
            // since the last row in: Pinpoint read, position filter + Limelight, shot solve, the whole button map,
            // and the motor / servo writes after it. aiming 1 = RT or LT held (turning to the shot), feed = transfer power.
            // Then position_ms split (limelight_ms: Limelight read and solve, slip_ms: drive wheel speeds, the first
            // bulk reads land here, filter_ms: Kalman update and speed), and the rest of loop(): tune_ms heading hold,
            // drive_ms drive motor writes, flywheel_ms flywheel control and write, intake_ms intake (and its current
            // read), servo_ms transfer and flower, rest_ms log row and telemetry, inside_ms all of loop(), sdk_ms the
            // time between loops (the SDK sending telemetry and reading gamepads). Rest and inside are one row late.
            // Limelight since the last row: ll_conn 1 = it answers, ll_results new results (with or without tags; 0 while
            // it answers = no frames), ll_frames frames with tags solved, ll_used poses the filter took, ll_tags most
            // tags in one frame, ll_pipe pipeline of the latest result, ll_why why the last solved frame wasn't used
            // (no tags, not HIVE ids, camera height off, CELL moving, heading check, tilt, outlier).
            // ll_err_x, ll_err_y Limelight minus the filter's estimate when the image was taken (in), ll_err_head_deg tag
            // heading minus odometry heading, ll_dist tag distance (in), means over the row's frames, blank with none
            // drive_mode: auto = Cayden teleop dpad / a drive (its step name after a colon), rb = right bumper turn,
            // aim = RT / LT aim, flower = flower turn, blank = by hand
            // ShotCounter dips that didn't count since the last row: sc_slow RPM sagged slowly (MAX_DROP_TIME), sc_low_amps
            // current under CONFIRM_AMPS, sc_amps the highest current read in those
            String status = bm.getLimelightStatus();
            log.append("# limelight ").append(status.isEmpty() ? "status not read at init" : status).append('\n');
            log.append("time_s,voltage,loop_ms_max,lf,rf,lb,rb,shoot_target_rpm,shoot_rpm,intake,intake_amps,heading_locked,balls,"
                    + "x,y,heading_deg,aim_err_deg,shot_distance,from_model,ll_result,pos_sigma,"
                    + "pinpoint_ms,position_ms,aim_ms,buttonmap_ms,output_ms,aiming,feed,"
                    + "limelight_ms,slip_ms,filter_ms,tune_ms,drive_ms,flywheel_ms,intake_ms,servo_ms,rest_ms,inside_ms,sdk_ms,"
                    + "shots_counted,sim_gap,needed_gap,best_gap,release_rpm,model_held,no_shot_blocked,"
                    + "ll_conn,ll_results,ll_frames,ll_used,ll_tags,ll_pipe,ll_why,sc_slow,sc_low_amps,sc_amps,"
                    + "ll_err_x,ll_err_y,ll_err_head_deg,ll_dist,drive_mode\n");
        }
        logFormatter.format("%.2f,%.2f,%.1f,%.2f,%.2f,%.2f,%.2f,%.0f,%.0f,%.2f,%.1f,%d,%d",
                matchTime.seconds(), lastVoltage, maxLoopSinceLog(), mp.lf, mp.rf, mp.lb, mp.rb,
                vals[0], shootRPM, vals[1],
                robot.intakeJamGuard != null ? robot.intakeJamGuard.getCurrent() : 0,
                robot.isHeadingLocked() ? 1 : 0, bm.getBallCount());
        KalmanPositionFilter.FieldPosition p = bm.getLastPosition();
        if (p != null) {
            logFormatter.format(",%.2f,%.2f,%.2f", p.xInches, p.yInches, Math.toDegrees(p.headingRadians));
        } else {
            log.append(",,,");
        }
        ShotCalculator.Shot shot = bm.getShot();
        if (shot != null && shot.valid) {
            logFormatter.format(",%.2f,%.1f,%d", Math.toDegrees(bm.getHeadingError()), shot.distance, shot.fromModel ? 1 : 0);
        } else {
            log.append(",,,");
        }
        bm.takeSectionMaxMs(sectionMs);
        logFormatter.format(",%d,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%.2f", bm.getLimelightResult(), bm.getPositionSigma(),
                sectionMs[0], sectionMs[1], sectionMs[2], maxButtonMapMs, maxOutputMs, bm.isAiming() ? 1 : 0, vals[2]);
        logFormatter.format(",%.1f,%.1f,%.1f", sectionMs[3], sectionMs[4], sectionMs[5]);
        for (int i = 0; i < partMaxMs.length; i++) {
            logFormatter.format(",%.1f", partMaxMs[i]);
            partMaxMs[i] = 0;
        }
        // All shots the counter found, also the ones while the ball count was already 0
        logFormatter.format(",%d", bm.getShotsCounted());
        // Auto shoot: simulated gap for a ball fed now, the gap it needs and the model's best, inches (blank = not simulated)
        if (Double.isFinite(bm.getSimGap())) {
            logFormatter.format(",%.2f,%.2f,%.2f,%.1f", bm.getSimGap(), bm.getNeededGap(),
                    shot != null ? shot.clearance : Double.NaN, bm.getReleaseRPM());
        } else {
            log.append(",,,,");
        }
        // 1 = the model found no shot and the last good heading was held (ShotCalculator.MODEL_HOLD_SECONDS)
        log.append(shot != null && shot.modelHeld ? ",1" : ",0");
        // 1 = auto shoot held back because the model found no shot from here
        log.append(bm.isNoShotBlocked() ? ",1" : ",0");
        String why = bm.takeLimelightRow(limelightRow);
        logFormatter.format(",%d,%d,%d,%d,%d,%d,%s", bm.isLimelightConnected() ? 1 : 0, limelightRow[0], limelightRow[1],
                limelightRow[2], limelightRow[3], bm.getLimelightPipeline(), why);
        bm.takeShotCounterRejects(counterRejects);
        logFormatter.format(",%.0f,%.0f,%.2f", counterRejects[0], counterRejects[1], counterRejects[2]);
        bm.takeLimelightErrorRow(limelightError);
        for (int i = 0; i < 4; i++) {
            log.append(',');
            if (!Double.isNaN(limelightError[i])) {
                logFormatter.format(i == 3 ? "%.1f" : "%.3f", limelightError[i]);
            }
        }
        log.append(',').append(bm.getDriveMode());
        log.append('\n');
        maxButtonMapMs = 0;
        maxOutputMs = 0;
        logRows++;
    }

    // Slowest loop since the last row, shows lag spikes the average hides
    private double maxLoopSinceLog() {
        double m = maxLoopMs;
        maxLoopMs = 0;
        return m;
    }

    @Override
    public void stop() {
        if (fileBase == null) {
            // Stopped before play
            return;
        }
        if (isLogging()) {
            saveNew();
        }
        if (saver != null) {
            saver.shutdown();
            try {
                saver.awaitTermination(2, TimeUnit.SECONDS);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }
    }

    // Adds what's new since the last save to the end of the files, e.g. TeleOpWorkingBotBlue_1201_153012_log.csv.
    // Only the new text is copied here, the writing is on the saver thread, in order
    private void saveNew() {
        if (logRows == 0) {
            return;
        }
        String newLog = log.length() > savedLogChars ? log.substring(savedLogChars) : "";
        savedLogChars = log.length();
        String newTags = "";
        if (bm != null && bm.tagShots) {
            String tags = bm.getTagEvents();
            newTags = tags.length() > savedTagChars ? tags.substring(savedTagChars) : "";
            savedTagChars = tags.length();
        }
        if (newLog.isEmpty() && newTags.isEmpty()) {
            return;
        }
        if (saver == null) {
            saver = Executors.newSingleThreadExecutor();
        }
        final File logFile = AppUtil.getInstance().getSettingsFile(fileBase + "_log.csv");
        final File tagFile = AppUtil.getInstance().getSettingsFile(fileBase + "_tags.csv");
        final String logPart = newLog, tagPart = newTags;
        saver.execute(() -> {
            appendTo(logFile, logPart);
            appendTo(tagFile, tagPart);
        });
    }

    private static void appendTo(File file, String text) {
        if (text.isEmpty()) {
            return;
        }
        try (FileOutputStream out = new FileOutputStream(file, true)) {
            out.write(text.getBytes(StandardCharsets.UTF_8));
        } catch (Exception e) {
            // A failed save only loses log rows, never stops the robot
        }
    }
}
