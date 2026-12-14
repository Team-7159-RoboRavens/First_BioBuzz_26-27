package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.nio.charset.StandardCharsets;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

public class TeleOpData {
    public static double frameTime = 0;
    // Where the last auto ended, teleop starts its field position from here (null if no auto ran)
    public static Pose autoEndPose = null;
    // True once the auto ran to its end (parked or out of time), false while it can still be cut off
    public static boolean autoFinished = false;
    // Alliance of the auto that saved it, teleop only uses its own alliance's pose
    public static boolean autoRed = false;
    // When autoEndPose was last set (System.nanoTime), 0 if never
    public static long autoEndNanos = 0;
    // Same time on the wall clock, the only one that means anything after an app restart
    private static long autoEndWallMillis = 0;
    // Field velocity at the save, in/s, and true once the robot was still for the save (AutoEndSave)
    public static double autoEndVx = 0, autoEndVy = 0;
    public static boolean autoSettled = false;

    // The Pinpoint's own pose read at teleop init before Robot resets it (null = not read). In an auto Pedro keeps the
    // Pinpoint's pose = the field pose, and the Pinpoint keeps counting through stop, op mode changes and app crashes
    public static Pose pinpointAtInit = null;
    // The Pinpoint is trusted when it's at most this far from the saved pose (further = reset or another frame)
    public static double PINPOINT_MAX_MOVE = 48;
    public static double PINPOINT_MAX_TURN_DEG = 120;
    // The roll after a hub power loss: motors unpowered, so it coasts. Pedro's tuned natural deceleration, in/s^2
    // (Constants naturalForwardDeceleration / naturalStrafeDeceleration), about 35 in from full speed
    public static double COAST_DECEL_FORWARD = 60.14, COAST_DECEL_STRAFE = 61.79;
    // How the start pose was found, for the init telemetry
    public static String autoPoseSource = "";

    // The pose is also written to these files, in turn, so a teleop after a hub power loss or app restart still finds
    // it. Two so a power cut mid write still leaves the other one whole (each line has a checksum)
    private static final String[] FILE_NAMES = {"auto_end_pose_a.txt", "auto_end_pose_b.txt"};
    private static int nextFile = 0;
    // One write at a time: a save that comes while one is still going is skipped (the next one is newer anyway)
    private static final java.util.concurrent.atomic.AtomicBoolean writing =
            new java.util.concurrent.atomic.AtomicBoolean(false);
    // Seconds between file writes while the auto runs (stop() always writes)
    public static double FILE_SAVE_SECONDS = 0.1;
    private static long lastFileNanos = 0;
    private static ExecutorService saver;

    // Autos call this in init, before any save
    public static void setAutoAlliance(boolean red) {
        autoRed = red;
    }

    // Autos call this every loop, with the field velocity so a crash can be rolled forward
    public static void setAutoEndPose(Pose pose, boolean finished, double vx, double vy) {
        autoEndVx = vx;
        autoEndVy = vy;
        autoSettled = false;
        setPose(pose, finished);
    }

    // At init, the robot is still
    public static void setAutoEndPose(Pose pose, boolean finished) {
        setAutoEndPose(pose, finished, 0, 0);
    }

    private static void setPose(Pose pose, boolean finished) {
        autoEndPose = pose;
        autoFinished = finished;
        autoEndNanos = System.nanoTime();
        autoEndWallMillis = System.currentTimeMillis();
        if (autoEndNanos - lastFileNanos >= FILE_SAVE_SECONDS * 1e9 && !writing.get()) {
            writeFile();
        }
    }

    // The last save in stop(), robot still: written now
    public static void saveAutoEndPoseNow(Pose pose, boolean finished) {
        autoEndVx = autoEndVy = 0;
        autoSettled = true;
        setPose(pose, finished);
        writeFile();
    }

    // Call in Robot before the Pinpoint is reset
    public static void readPinpointBeforeReset(GoBildaPinpointDriver pinpoint) {
        pinpointAtInit = null;
        try {
            pinpoint.update();
            if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
                return;
            }
            Pose p = new Pose(pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH),
                    pinpoint.getHeading(AngleUnit.RADIANS));
            if (Double.isFinite(p.x()) && Double.isFinite(p.y()) && Double.isFinite(p.heading())) {
                pinpointAtInit = p;
            }
        } catch (RuntimeException e) {
            // No Pinpoint answer, the saved pose is used
        }
    }

    // Where the robot is now, from the saved auto pose: the Pinpoint's own count if it still has the auto's frame
    // (catches the roll after a crash and any push after the stop), else the save rolled forward by its speed if it
    // wasn't the still final save (a crash), else the save
    public static Pose currentAutoPose() {
        Pose saved = autoEndPose;
        if (saved == null) {
            return null;
        }
        Pose pp = pinpointAtInit;
        // A Pinpoint that lost power starts over at (0, 0), which no robot center can really be at
        if (pp != null && Math.hypot(pp.x(), pp.y()) < 2) {
            pp = null;
        }
        if (pp != null && Math.hypot(pp.x() - saved.x(), pp.y() - saved.y()) <= PINPOINT_MAX_MOVE
                && Math.abs(Math.IEEEremainder(pp.heading() - saved.heading(), 2 * Math.PI))
                <= Math.toRadians(PINPOINT_MAX_TURN_DEG)) {
            autoPoseSource = String.format(Locale.US, "odometry, %.1f in from the save",
                    Math.hypot(pp.x() - saved.x(), pp.y() - saved.y()));
            return pp;
        }
        if (autoSettled || Math.hypot(autoEndVx, autoEndVy) < 1) {
            autoPoseSource = "saved pose";
            return saved;
        }
        // Lost power mid move (the Pinpoint lost its count too): robot frame speed, coasting distance v^2 / 2a each
        // way, back to the field. Plus half a file save gap of travel
        double c = Math.cos(saved.heading()), s = Math.sin(saved.heading());
        double vf = autoEndVx * c + autoEndVy * s, vs = -autoEndVx * s + autoEndVy * c;
        double gap = FILE_SAVE_SECONDS / 2;
        double df = vf * Math.abs(vf) / (2 * COAST_DECEL_FORWARD) + vf * gap;
        double ds = vs * Math.abs(vs) / (2 * COAST_DECEL_STRAFE) + vs * gap;
        double dx = df * c - ds * s, dy = df * s + ds * c;
        autoPoseSource = String.format(Locale.US, "save + %.1f in roll (no odometry)", Math.hypot(dx, dy));
        return new Pose(saved.x() + dx, saved.y() + dy, saved.heading());
    }

    // Seconds since the auto last set its pose, infinite without one
    public static double autoEndAgeSeconds() {
        if (autoEndPose == null) {
            return Double.POSITIVE_INFINITY;
        }
        if (autoEndNanos != 0) {
            return (System.nanoTime() - autoEndNanos) / 1e9;
        }
        // After a power loss the hub's clock can be off until the Driver Station sets it: a save "from the future"
        // has an unknown age, counted as fresh (0)
        return Math.max(0, (System.currentTimeMillis() - autoEndWallMillis) / 1000.0);
    }

    // True when the age above is only a guess (the save looks newer than now)
    public static boolean autoEndAgeUnknown() {
        return autoEndPose != null && autoEndNanos == 0 && System.currentTimeMillis() < autoEndWallMillis;
    }

    // After an app restart the static pose is gone: reads it back from the newer whole file. Call before
    // autoEndAgeSeconds()
    public static void loadAutoEndPose() {
        if (autoEndPose != null) {
            return;
        }
        String[] best = null;
        long bestMillis = Long.MIN_VALUE;
        for (File f : files()) {
            String[] fields = readFile(f);
            if (fields != null && Long.parseLong(fields[4]) > bestMillis) {
                best = fields;
                bestMillis = Long.parseLong(fields[4]);
            }
        }
        if (best == null) {
            return;
        }
        autoFinished = best[3].equals("1");
        autoEndWallMillis = bestMillis;
        autoEndVx = Double.parseDouble(best[5]);
        autoEndVy = Double.parseDouble(best[6]);
        autoSettled = best[7].equals("1");
        autoRed = best[8].equals("1");
        // Wall clock age only, nanoTime from another app run means nothing
        autoEndNanos = 0;
        autoEndPose = new Pose(Double.parseDouble(best[0]), Double.parseDouble(best[1]), Double.parseDouble(best[2]));
    }

    // The fields of one file, null if missing, half written or the checksum is off
    private static String[] readFile(File f) {
        try {
            byte[] buf = new byte[256];
            int n;
            try (FileInputStream in = new FileInputStream(f)) {
                n = in.read(buf);
            }
            String line = new String(buf, 0, Math.max(n, 0), StandardCharsets.UTF_8).trim();
            int cut = line.lastIndexOf(',');
            String body = line.substring(0, cut);
            if (crc(body) != Long.parseLong(line.substring(cut + 1))) {
                return null;
            }
            String[] fields = body.split(",");
            for (int i = 0; i < 3; i++) {
                Double.parseDouble(fields[i]);
            }
            Long.parseLong(fields[4]);
            return fields.length == 9 ? fields : null;
        } catch (Exception e) {
            return null;
        }
    }

    private static long crc(String text) {
        java.util.zip.CRC32 c = new java.util.zip.CRC32();
        c.update(text.getBytes(StandardCharsets.UTF_8));
        return c.getValue();
    }

    // Used once: a later teleop run starts somewhere else
    public static void clearAutoEndPose() {
        autoEndPose = null;
        autoEndNanos = 0;
        final File[] fs = files();
        executor().execute(() -> {
            for (File f : fs) {
                f.delete();
            }
        });
    }

    private static File[] files() {
        return new File[]{AppUtil.getInstance().getSettingsFile(FILE_NAMES[0]),
                AppUtil.getInstance().getSettingsFile(FILE_NAMES[1])};
    }

    private static synchronized ExecutorService executor() {
        if (saver == null) {
            saver = Executors.newSingleThreadExecutor();
        }
        return saver;
    }

    // On a background thread so the loop never waits for the flash. Each write goes to the other file and is synced
    // to the flash before the next, so a power cut leaves at least one whole save at most ~0.2 s old
    private static void writeFile() {
        lastFileNanos = System.nanoTime();
        Pose p = autoEndPose;
        if (p == null) {
            return;
        }
        String body = String.format(Locale.US, "%.4f,%.4f,%.6f,%d,%d,%.3f,%.3f,%d,%d", p.x(), p.y(), p.heading(),
                autoFinished ? 1 : 0, autoEndWallMillis, autoEndVx, autoEndVy, autoSettled ? 1 : 0, autoRed ? 1 : 0);
        final String text = body + "," + crc(body) + "\n";
        final File f = files()[nextFile];
        nextFile = 1 - nextFile;
        writing.set(true);
        executor().execute(() -> {
            try (FileOutputStream out = new FileOutputStream(f)) {
                out.write(text.getBytes(StandardCharsets.UTF_8));
                out.getFD().sync();
            } catch (Exception e) {
                // A failed save only means an older pose after a crash
            } finally {
                writing.set(false);
            }
        });
    }
}
