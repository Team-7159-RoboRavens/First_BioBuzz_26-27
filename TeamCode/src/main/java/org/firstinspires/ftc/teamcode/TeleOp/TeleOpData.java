package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.math.Pose;

public class TeleOpData {
    public static double frameTime = 0;
    // Where the last auto ended, teleop starts its field position from here (null if no auto ran)
    public static Pose autoEndPose = null;
    // When autoEndPose was last set (System.nanoTime), 0 if never
    public static long autoEndNanos = 0;

    // Autos call this every loop and in stop()
    public static void setAutoEndPose(Pose pose) {
        autoEndPose = pose;
        autoEndNanos = System.nanoTime();
    }

    // Seconds since the auto last set its pose, infinite without one
    public static double autoEndAgeSeconds() {
        return autoEndPose == null || autoEndNanos == 0
                ? Double.POSITIVE_INFINITY : (System.nanoTime() - autoEndNanos) / 1e9;
    }
}
