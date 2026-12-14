package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.TeleOp.TeleOpData;

import java.util.List;

// Last pose save in an auto's stop(). Stopped mid path the robot is still moving (up to ~13 in to stop from full
// speed), so it brakes and keeps reading odometry until the robot is still, then saves where it really ended
public class AutoEndSave {
    // Still once slower than this, in/s and deg/s
    public static double STILL_SPEED = 1.0;
    public static double STILL_TURN_DEG = 5;
    // Reads at most this long. The SDK restarts the robot if stop() takes over msStuckDetectStop (raised in setUp)
    public static double MAX_SECONDS = 1.2;

    // Call from init(): room for the settle in stop()
    public static void setUp(com.qualcomm.robotcore.eventloop.opmode.OpMode op) {
        op.msStuckDetectStop = Math.max(op.msStuckDetectStop, 3000);
    }

    public static Pose settleAndSave(Follower follower, List<LynxModule> hubs, HardwareMap hw, boolean finished) {
        follower.stop();
        follower.drivetrain.stop();
        // Brake, not coast, so it stops fast and doesn't roll on after the save
        for (String name : new String[]{"leftFront", "leftBack", "rightFront", "rightBack"}) {
            try {
                hw.get(DcMotor.class, name).setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            } catch (RuntimeException e) {
                // Not in the config, nothing to brake
            }
        }
        long start = System.nanoTime();
        Pose pose = follower.pose();
        while ((System.nanoTime() - start) / 1e9 < MAX_SECONDS) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }
            follower.localizer.update();
            pose = follower.pose();
            TeleOpData.setAutoEndPose(pose, finished, follower.localizer.velocity().vx, follower.localizer.velocity().vy);
            boolean still = follower.localizer.velocity().linSpeed() < STILL_SPEED
                    && Math.abs(follower.localizer.velocity().omega) < Math.toRadians(STILL_TURN_DEG);
            // A few reads first, the velocity lags a loop
            if (still && (System.nanoTime() - start) / 1e9 > 0.05) {
                break;
            }
            try {
                Thread.sleep(5);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            }
        }
        TeleOpData.saveAutoEndPoseNow(pose, finished);
        return pose;
    }
}
