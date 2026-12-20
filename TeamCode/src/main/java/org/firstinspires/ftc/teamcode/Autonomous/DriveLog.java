package org.firstinspires.ftc.teamcode.Autonomous;

import android.util.Log;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

// Every auto loop's drive numbers, saved on stop to <OpMode>_<MMdd_HHmmss>_drive.csv in FIRST/settings.
// For measuring acceleration, braking and wheel slip (drive gear ratio question, 2026-12-08).
// Columns: t, path state, path time, x, y, heading_deg, vx, vy (field in/s, Pedro), omega_dps,
// lf, rf, lb, rb power (what Pedro sent), lf_v, rf_v, lb_v, rb_v wheel encoder ticks/s, voltage
// (read every 0.5 s), braking (Foresight), heading_err_deg, path_err_in, busy, loop_ms, intake, intake_amps, jam,
// transfer, flower, fly_rpm, fly_target (set RPM, code units), fly_ramping (1 = spin up ramp, not yet at speed control)
public class DriveLog {
    public static boolean ENABLED = true;
    // Voltage is a separate hub read, so not every loop
    private static final double VOLTAGE_READ_SECONDS = 0.5;
    // About 30 s of loops
    private static final int START_CAPACITY = 600_000;

    private final DcMotorEx lf, rf, lb, rb;
    private final VoltageSensor voltageSensor;
    private final StringBuilder rows = new StringBuilder(START_CAPACITY);
    private final String fileName;
    private double voltage = 0;
    private double lastVoltageTime = -1;
    private double lastTime = -1;
    private boolean saved = false;

    public DriveLog(HardwareMap hardwareMap, String opModeName) {
        lf = hardwareMap.get(DcMotorEx.class, "leftFront");
        rf = hardwareMap.get(DcMotorEx.class, "rightFront");
        lb = hardwareMap.get(DcMotorEx.class, "leftBack");
        rb = hardwareMap.get(DcMotorEx.class, "rightBack");
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        fileName = opModeName + "_" + new SimpleDateFormat("MMdd_HHmmss", Locale.US).format(new Date()) + "_drive.csv";
        rows.append("t,state,path_t,x,y,heading_deg,vx,vy,omega_dps,lf,rf,lb,rb,lf_v,rf_v,lb_v,rb_v,voltage,")
                .append("braking,heading_err_deg,path_err_in,busy,loop_ms,intake,intake_amps,jam,transfer,flower,")
                .append("fly_rpm,fly_target,fly_ramping\n");
    }

    // Mechanism state for the next record(): intake power sent, its last current read (amps, only read while it
    // pulls in), jam guard (1 = reversing, 2 = gave up), transfer on, flower position
    private double intakePower, intakeAmps, flower;
    private int jam;
    private boolean transfer;
    private double flyRPM, flyTarget;
    private boolean flyRamping;
    public void setMechanisms(double intakePower, double intakeAmps, int jam, boolean transfer, double flower) {
        this.intakePower = intakePower;
        this.intakeAmps = intakeAmps;
        this.jam = jam;
        this.transfer = transfer;
        this.flower = flower;
    }

    // Flywheel for the next record(): RPM now, its set RPM, spin up ramp on (2026-12-19, volley 1 waits 1.3-4.7 s)
    public void setFlywheel(double rpm, double target, boolean ramping) {
        flyRPM = rpm;
        flyTarget = target;
        flyRamping = ramping;
    }

    // Call once per loop after follower.update(). getPower() is the cached last command and getVelocity()
    // comes from the bulk read, so this adds no hub reads except the voltage
    public void record(double t, String state, double pathTime, Follower follower) {
        if (!ENABLED || saved) return;
        if (lastVoltageTime < 0 || t - lastVoltageTime >= VOLTAGE_READ_SECONDS) {
            voltage = voltageSensor.getVoltage();
            lastVoltageTime = t;
        }
        double loopMs = lastTime < 0 ? 0 : (t - lastTime) * 1000;
        lastTime = t;
        Pose p = follower.pose();
        Velocity v = follower.velocity();
        boolean braking = false;
        double headingErr = 0, pathErr = 0;
        if (follower.following() && follower.algorithm() instanceof Foresight) {
            Foresight f = (Foresight) follower.algorithm();
            braking = f.isBraking();
            headingErr = Math.toDegrees(f.headingError());
            pathErr = f.translationalError();
        }
        num(t, 3).append(state).append(',');
        num(pathTime, 3);
        num(p.x(), 2);
        num(p.y(), 2);
        num(Math.toDegrees(p.heading()), 1);
        num(v.vx, 1);
        num(v.vy, 1);
        num(Math.toDegrees(v.omega), 1);
        num(lf.getPower(), 3);
        num(rf.getPower(), 3);
        num(lb.getPower(), 3);
        num(rb.getPower(), 3);
        num(lf.getVelocity(), 0);
        num(rf.getVelocity(), 0);
        num(lb.getVelocity(), 0);
        num(rb.getVelocity(), 0);
        num(voltage, 2);
        rows.append(braking ? 1 : 0).append(',');
        num(headingErr, 1);
        num(pathErr, 2);
        rows.append(follower.isBusy() ? 1 : 0).append(',');
        rows.append(Math.round(loopMs * 10) / 10.0).append(',');
        num(intakePower, 2);
        num(intakeAmps, 2);
        rows.append(jam).append(',');
        rows.append(transfer ? 1 : 0).append(',');
        rows.append(Math.round(flower * 1000) / 1000.0).append(',');
        num(flyRPM, 1);
        num(flyTarget, 1);
        rows.append(flyRamping ? 1 : 0).append('\n');
    }

    // Fixed decimals without String.format, which is slow every loop
    private StringBuilder num(double value, int decimals) {
        if (Double.isNaN(value)) return rows.append(',');
        double scale = decimals == 0 ? 1 : decimals == 1 ? 10 : decimals == 2 ? 100 : 1000;
        long scaled = Math.round(value * scale);
        if (decimals == 0) return rows.append(scaled).append(',');
        if (scaled < 0) {
            rows.append('-');
            scaled = -scaled;
        }
        rows.append(scaled / (long) scale).append('.');
        String frac = Long.toString(scaled % (long) scale);
        for (int i = frac.length(); i < decimals; i++) rows.append('0');
        return rows.append(frac).append(',');
    }

    public void save() {
        if (!ENABLED || saved) return;
        saved = true;
        try {
            ReadWriteFile.writeFile(AppUtil.getInstance().getSettingsFile(fileName), rows.toString());
            Log.i("DriveLog", "saved " + fileName);
        } catch (RuntimeException e) {
            Log.e("DriveLog", "could not save " + fileName, e);
        }
    }
}
