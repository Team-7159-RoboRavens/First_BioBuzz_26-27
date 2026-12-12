package org.firstinspires.ftc.teamcode.Limelight;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Robot;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

// Wraps a Limelight3A vision sensor, exposing pipeline switching and simple
// getters for AprilTag (fiducial) and color-blob results.
public class Limelight {
    public static final int PIPELINE_COLOR = 1;
    public static final int PIPELINE_APRILTAG = 0;

    public final Limelight3A limelight;

    // How often the SDK asks the Limelight for a new result. It was 100, which is more traffic than needed
    // (the camera only makes about 20 to 50 new frames a second). Lower = less load on the Control Hub connection
    public static int POLL_RATE_HZ = 20;

    public LLResult latestResult;
    // Limelight timestamp of the last frame isNewFrame() said yes to
    private double lastFrameTimestamp = Double.NaN;
    // Limelight timestamp of the last result seen by update(), with or without tags, and how many new ones came
    private double lastResultTimestamp = Double.NaN;
    private int newResults = 0;
    private List<LLResultTypes.FiducialResult> fiducialResults = new ArrayList<>();
    private List<LLResultTypes.ColorResult> colorResults = new ArrayList<>();

    /**
     * @param robot robot used to look up the Limelight3A device from its hardware map
     *              (device must be configured with the name "limelight")
     */
    public Limelight(Robot robot) {
        this(robot.getHardwareMap());
    }

    public Limelight(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        // 1. CRITICAL MISSING STEP: Set the polling speed (100 times per second)
        limelight.setPollRateHz(POLL_RATE_HZ);

        limelight.pipelineSwitch(PIPELINE_APRILTAG);
        limelight.start();

        // Give the network connection a moment to flush and stabilize
        long startTime = System.currentTimeMillis();
        while (!limelight.isConnected() && (System.currentTimeMillis() - startTime < 2000)) {
            try {
                Thread.sleep(50);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }
    }
    public List<LLResultTypes.FiducialResult> getFiducialResults(){
        return fiducialResults;
    }
    public void update() {
        latestResult = limelight.getLatestResult();
        if (latestResult != null && latestResult.getTimestamp() != lastResultTimestamp) {
            lastResultTimestamp = latestResult.getTimestamp();
            newResults++;
        }
        if (latestResult != null && latestResult.isValid()) {
            fiducialResults = latestResult.getFiducialResults();
            colorResults = latestResult.getColorResults();
        } else {
            // shared empty lists, so a loop with no result makes no garbage
            fiducialResults = Collections.emptyList();
            colorResults = Collections.emptyList();
        }
    }

    // True once per new camera frame with a valid result, the SDK hands back the same frame between new ones
    public boolean isNewFrame() {
        if (latestResult == null || !latestResult.isValid()) {
            return false;
        }
        double timestamp = latestResult.getTimestamp();
        if (timestamp == lastFrameTimestamp) {
            return false;
        }
        lastFrameTimestamp = timestamp;
        return true;
    }

    // New results (with or without tags) since the last call. 0 while it answers = the camera isn't making frames
    public int takeNewResults() {
        int n = newResults;
        newResults = 0;
        return n;
    }

    // Pipeline index of the latest result, -1 without one
    public int getResultPipeline() {
        return latestResult != null ? latestResult.getPipelineIndex() : -1;
    }

    // Asks the Limelight for its status (a web request, a few ms, so not in the loop): pipeline, type, fps, temperature.
    // Null if it doesn't answer
    public String readStatus() {
        try {
            LLStatus status = limelight.getStatus();
            if (status == null) {
                return null;
            }
            return String.format(java.util.Locale.US, "pipeline %d %s, %.0f fps, %.0f C",
                    status.getPipelineIndex(), status.getPipelineType(), status.getFps(), status.getTemp());
        } catch (Exception e) {
            return null;
        }
    }

    // True if the SDK got an answer from the Limelight recently (it can be connected and still see no tags)
    public boolean isConnected() {
        return limelight.isConnected();
    }

    // The SDK's description of the connection, with the address from the robot config
    public String getConnectionInfo() {
        return limelight.getConnectionInfo();
    }

    // Added to the Limelight's own latency, seconds. 2026-12-11 teleop logs, 3923 Limelight rows at 15+ in/s within
    // 60 in: its pose sat a median 13.6 ms of travel behind the filter's estimate at the reported image time (~0.4 in
    // at 30 in/s, pulling the estimate back while driving). Check ll_err along the travel direction goes to ~0
    public static double EXTRA_LATENCY_SECONDS = 0.014;

    // Seconds from when the frame was taken until now
    public double getLatencySeconds() {
        if (latestResult == null) {
            return 0;
        }
        return (latestResult.getCaptureLatency() + latestResult.getTargetingLatency() + latestResult.getStaleness()) / 1000.0
                + EXTRA_LATENCY_SECONDS;
    }

    // Switches to the color-blob detection pipeline.
    public void useColorPipeline() {
        limelight.pipelineSwitch(PIPELINE_COLOR);
    }

    // Switches to the AprilTag detection pipeline.
    public void useAprilTagPipeline() {
        limelight.pipelineSwitch(PIPELINE_APRILTAG);
    }

    /**
     * @param index pipeline index to switch to
     */
    public void switchPipeline(int index) {
        limelight.pipelineSwitch(index);
    }

    /**
     * @return index of the pipeline currently active on the Limelight
     */
    public int getPipelineIndex() {
        return limelight.getStatus().getPipelineIndex();
    }

    /**
     * @return true if the latest result exists and contains valid target data
     */
    public boolean hasValidResult() {
        return latestResult != null && latestResult.isValid();
    }

    /**
     * @return horizontal angle offset from the crosshair to the primary target, in degrees
     */
    public double getTargetXOffset() {
        return hasValidResult() ? latestResult.getTx() : 0.0;
    }

    /**
     * @return vertical angle offset from the crosshair to the primary target, in degrees
     */
    public double getTargetYOffset() {
        return hasValidResult() ? latestResult.getTy() : 0.0;
    }

    /**
     * @return id of the first detected AprilTag, or -1 if none is visible
     */
    public int getAprilTagId() {
        if (fiducialResults == null || fiducialResults.isEmpty()) {
            return -1;
        }
        return fiducialResults.get(0).getFiducialId();
    }

    /**
     * @return straight-line distance from the camera to the first detected AprilTag, in meters,
     *         or -1 if none is visible
     */
    public double getAprilTagDistance3D() {
        if (fiducialResults == null || fiducialResults.isEmpty()) {
            return -1;
        }
        Position pos = fiducialResults.get(0).getTargetPoseCameraSpace().getPosition();
        return Math.sqrt(pos.x * pos.x + pos.y * pos.y + pos.z * pos.z);
    }
    // horizontal distance (ignoring height) from the camera to the first detected AprilTag, in meters, or -1 if none is visible
    public double getAprilTagDistance2D() {
        if (fiducialResults == null || fiducialResults.isEmpty()) {
            return -1;
        }
        Position pos = fiducialResults.get(0).getTargetPoseCameraSpace().getPosition();
        return Math.sqrt(pos.x * pos.x + pos.z * pos.z);
    }


    /**
     * @return horizontal angle offset to the first detected AprilTag, in degrees,
     *         or 0 if none is visible
     */
    public double getAprilTagAngleXOffset() {
        if (fiducialResults == null || fiducialResults.isEmpty()) {
            return 0.0;
        }
        return fiducialResults.get(0).getTargetXDegrees();
    }
    public double getAprilTagAngleYOffset() {
        if (fiducialResults == null || fiducialResults.isEmpty()) {
            return 0.0;
        }
        return fiducialResults.get(0).getTargetYDegrees();
    }

    /**
     * @return true if at least one color blob is currently visible
     */
    public boolean hasColorBlob() {
        return colorResults != null && !colorResults.isEmpty();
    }

    /**
     * @return horizontal angle offset to the first detected color blob, in degrees,
     *         or 0 if none is visible
     */
    public double getColorBlobXOffset(int id) {
        if (id < 0 || id >= colorResults.size()) {
            return 0.0;
        }
        return colorResults.get(id).getTargetXDegrees();
    }

    /**
     * @return vertical angle offset to the first detected color blob, in degrees,
     *         or 0 if none is visible
     */
    public double getColorBlobYOffset(int id) {
        if (id < 0 || id >= colorResults.size()) {
            return 0.0;
        }
        return colorResults.get(id).getTargetYDegrees();
    }
    public double getColorBlobXSize(int id) {
        if (id < 0 || id >= colorResults.size()) {
            return 0.0;
        }
        return colorResults.get(id).getTargetXPixels();
    }
    public double getColorBlobYSize(int id) {
        if (id < 0 || id >= colorResults.size()) {
            return 0.0;
        }
        return colorResults.get(id).getTargetYPixels();
    }

    /**
     * @return number of color blobs currently detected
     */
    public int getColorBlobCount() {
        return colorResults == null ? 0 : colorResults.size();
    }

    // Stops polling the Limelight for new results. Call when the sensor is no longer needed.
    public void stop() {
        limelight.stop();
    }
}
