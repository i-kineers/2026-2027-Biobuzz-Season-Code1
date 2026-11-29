package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import java.util.List;

public class VisionSubsystem {

    private final Limelight3A limelight;
    private LLResult result;
    List<LLResultTypes.FiducialResult> tags;

    public VisionSubsystem(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.setPollRateHz(100);
        limelight.start();

    }

    public void update() {
        result = limelight.getLatestResult();

        if (result == null
                || !result.isValid()
                || result.getStaleness() > 100) {

            tags = null;
            return;
        }

        tags = result.getFiducialResults();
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
