package org.firstinspires.ftc.teamcode.TeleOp;


import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.ButtonMaps.WorkingBotButtonMap;
import org.firstinspires.ftc.teamcode.Localization.KalmanPositionFilter;
import org.firstinspires.ftc.teamcode.Shooter.ShotCalculator;
import org.firstinspires.ftc.teamcode.MotorPowers;
import org.firstinspires.ftc.teamcode.Robot;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ReadWriteFile;

import java.io.File;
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

    // Log: a row every LOG_EVERY loops (about 10 per second), saved to teleop_log.csv when the op mode stops
    private static final int LOG_EVERY = 5;
    private static final int MAX_LOG_ROWS = 6000;
    private final StringBuilder log = new StringBuilder();
    // Writes rows straight into log, no new Formatter or String per row
    private final Formatter logFormatter = new Formatter(log, Locale.US);
    private final ElapsedTime matchTime = new ElapsedTime();
    private int logRows = 0;
    private double lastVoltage = 0;
    private double maxLoopMs = 0;
    // Slowest button map / output time since the last log row, ms, and the button map's own parts
    private double maxButtonMapMs = 0, maxOutputMs = 0;
    private final double[] sectionMs = new double[6];
    // The battery read is its own hub command and only shows on telemetry / the log, so it is read twice a second
    private static final double VOLTAGE_READ_SECONDS = 0.5;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private boolean haveVoltage = false;

    // Which HIVE to aim at and which wall is the park wall
    protected abstract boolean isRed();

    // ShootTest uses its own button map
    protected WorkingBotButtonMap createButtonMap() {
        return new WorkingBotButtonMap(this, robot, isRed());
    }

    @Override
    public void init() {
        robot = new Robot(hardwareMap, 10);
        bm = createButtonMap();
        bm.debugTelemetry = !isMatch();
        controlHubVoltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        // Heading hold, see InputHandling
        robot.inputHandlingEnabled = true;
    }

    @Override
    public void loop() {
        long loopStartNanos = System.nanoTime();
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
        if (frameCount % LOG_EVERY == 0) {
            // The flywheel's voltage compensation needs this even without the log
            readVoltageIfDue();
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

    // Battery voltage for the flywheel and telemetry, twice a second (each read is its own hub command)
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

    // One CSV row, kept in memory, the file is only written in stop()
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
            // time between loops (the SDK sending telemetry and reading gamepads). Rest and inside are one row late
            log.append("time_s,voltage,loop_ms_max,lf,rf,lb,rb,shoot_target_rpm,shoot_rpm,intake,intake_amps,heading_locked,balls,"
                    + "x,y,heading_deg,aim_err_deg,shot_distance,from_model,ll_result,pos_sigma,"
                    + "pinpoint_ms,position_ms,aim_ms,buttonmap_ms,output_ms,aiming,feed,"
                    + "limelight_ms,slip_ms,filter_ms,tune_ms,drive_ms,flywheel_ms,intake_ms,servo_ms,rest_ms,inside_ms,sdk_ms\n");
            matchTime.reset();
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
        if (logRows > 0) {
            File logFile = AppUtil.getInstance().getSettingsFile("teleop_log.csv");
            ReadWriteFile.writeFile(logFile, log.toString());
        }
    }
}
