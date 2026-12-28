package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import java.util.List;

public class VisionSubsystem {

    private final Limelight3A limelight;
    private LLResult result;
    List<LLResultTypes.FiducialResult> tags;
    public enum TipState { SEARCHING, LOCKED, TIPPED }

    // Tune these on the field
    private static final double LOCK_MS = 250;  // tags must be seen this long to lock
    private static final double LOST_MS = 150;  // tags must be gone this long to count as a tip
    private static final double LOCK_TX = 50;   // degrees from center needed to lock
    private static final double EDGE_TX = 60;   // beyond this, it probably left the frame

    private final ElapsedTime tipTimer = new ElapsedTime();
    private TipState tipState = TipState.SEARCHING;
    private boolean cameraOk = false;
    private boolean shotPending = false;
    private double lastTx = 0;
    private int tipCount = 0;

    public VisionSubsystem(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.setPollRateHz(100);
        limelight.start();

    }

    public void update() {
        result = limelight.getLatestResult();

        cameraOk = result != null && result.getStaleness() <= 100;


        tags = (cameraOk && result.isValid()) ? result.getFiducialResults() : null;
    }

    // Audience side is the left side if you are on the blue alliance
    public double[] getTagAngles(boolean isAudienceSide, boolean isBlue) {
        double[] angles = {
                Double.NaN,
                Double.NaN,
                Double.NaN,
                Double.NaN
        };

        if (tags == null) return angles;

        int[] targetIds;

        if (isBlue) {
            targetIds = isAudienceSide
                    ? new int[]{38, 39, 40, 41}
                    : new int[]{42, 43, 44, 45};
        } else {
            targetIds = isAudienceSide
                    ? new int[]{34, 35, 36, 37}
                    : new int[]{30, 31, 32, 33};
        }

        for (LLResultTypes.FiducialResult tag : tags) {
            for (int i = 0; i < targetIds.length; i++) {
                if (tag.getFiducialId() == targetIds[i]) {
                    angles[i] = tag.getTargetXDegrees();
                    break;
                }
            }
        }

        return angles;
    }
    /**
     * Detects when the hive tips. Call every loop, after update().
     *
     * 1. Averages the TX angles of the tags visible on our side.
     * 2. Updates the state:
     *
     *    SEARCHING: not shooting. Locks once the tags stay within
     *               LOCK_TX of center for LOCK_MS.
     *    LOCKED:    shooting allowed (if the camera is OK).
     *               - Tags visible: save their angle, restart timer.
     *               - Camera problem: not a tip, restart timer.
     *               - Lost past EDGE_TX: we turned away, go to SEARCHING.
     *               - Lost near center for LOST_MS: TIPPED, tipCount++.
     *    TIPPED:    not shooting. Re-locks the same way as SEARCHING.
     */
    public void updateTipDetection(boolean isBlue, boolean isAudienceSide) {
        double sum = 0;
        int count = 0;
        for (double angle : getTagAngles(isAudienceSide, isBlue)) {
            if (Double.isFinite(angle)) {
                sum += angle;
                count++;
            }
        }
        boolean visible = count > 0;
        double tx = visible ? sum / count : 0;

        switch (tipState) {
            case SEARCHING:
            case TIPPED:
                if (!visible || Math.abs(tx) > LOCK_TX) {
                    tipTimer.reset();
                } else if (tipTimer.milliseconds() >= LOCK_MS) {
                    tipState = TipState.LOCKED;
                    lastTx = tx;
                    tipTimer.reset();
                }
                break;

            case LOCKED:
                if (visible) {
                    lastTx = tx;
                    tipTimer.reset();
                } else if (!cameraOk) {
                    tipTimer.reset();
                } else if (Math.abs(lastTx) > EDGE_TX) {
                    tipState = TipState.SEARCHING;
                    tipTimer.reset();
                } else if (tipTimer.milliseconds() >= LOST_MS) {
                    tipState = TipState.TIPPED;
                    tipCount++;
                    tipTimer.reset();
                }
                break;
        }
    }
    public boolean canShoot() {
        return tipState == TipState.LOCKED && cameraOk;
    }

    public boolean hasTipped() {
        return tipState == TipState.TIPPED;
    }
    public void resetTipDetection() {
        tipState = TipState.SEARCHING;
        tipTimer.reset();
    }
    public TipState getTipState() {
        return tipState;
    }

    public int getTipCount() {
        return tipCount;
    }

    public void addTelemetry(Telemetry telemetry, boolean isAudienceSide, boolean isBlue) {
        telemetry.addLine("===== APRIL TAGS =====");

        double[] angles = getTagAngles(isAudienceSide, isBlue);

        int detectedTags = 0;

        for (int i = 0; i < angles.length; i++) {
            telemetry.addData("Tag " + (i + 1) + " TX", "%.2f", angles[i]);

            if (Double.isFinite(angles[i])) {
                detectedTags++;
            }
        }

        telemetry.addData("Detected Tags", detectedTags + "/4");
        telemetry.addData("Regression Available", detectedTags >= 2);

        telemetry.addLine("===== LIMELIGHT =====");
        getLimelightDebuggingTelemetry(telemetry);
    }

    public void getLimelightDebuggingTelemetry(Telemetry telemetry) {
        telemetry.addData("Connected", limelight.isConnected());
        telemetry.addData("Polling", limelight.isRunning());

        if (result == null) {
            telemetry.addLine("Result is NULL");
            return;
        }

        telemetry.addData("Pipeline Index", result.getPipelineIndex());
        telemetry.addData("Valid Result", result.isValid());
        telemetry.addData("Staleness (ms)", result.getStaleness());
    }

}
