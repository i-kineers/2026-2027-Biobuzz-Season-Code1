package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public class WebcamVisionSubsystem {

    public enum TipState { SEARCHING, LOCKED, TIPPED }

    // Must match the camera name in your robot configuration


    // Tune these on the field
    private static final double LOCK_MS = 250;   // hive seen this long to lock
    private static final double LOST_MS = 150;   // hive gone this long counts as a tip
    private static final double LOCK_DEG = 10;   // degrees from center needed to lock
    private static final double EDGE_DEG = 20;   // beyond this, it probably left the frame
    private static final double STALE_MS = 200;  // no new frame for this long = camera problem

    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;

    private final ElapsedTime tipTimer = new ElapsedTime();
    private final ElapsedTime frameTimer = new ElapsedTime();

    private List<AprilTagDetection> detections = new ArrayList<>();
    private boolean gotFrame = false;
    private boolean cameraOk = false;

    private TipState tipState = TipState.SEARCHING;
    private double lastBearing = 0;
    private int tipCount = 0;

    public WebcamVisionSubsystem(HardwareMap hardwareMap) {
        aprilTag = AprilTagProcessor.easyCreateWithDefaults();
        visionPortal = VisionPortal.easyCreateWithDefaults(
                hardwareMap.get(WebcamName.class, "Webcam 1"), aprilTag);
    }

    /** Call every loop, before updateTipDetection(). */
    public void update() {
        // null means there is no new frame since the last call
        List<AprilTagDetection> fresh = aprilTag.getFreshDetections();
        if (fresh != null) {
            detections = fresh;
            gotFrame = true;
            frameTimer.reset();
        }

        cameraOk = gotFrame
                && visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING
                && frameTimer.milliseconds() <= STALE_MS;
    }

    /** The hive cluster for our side, or null if it isn't seen. */
    private AprilTagClusterDetection findHive(boolean isBlue, boolean isAudienceSide) {
        if (!cameraOk) return null;

        String alliance = isBlue ? "B" : "R";
        String side = isAudienceSide ? "AUDIENCE" : "SCORING";

        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection)) continue;

            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            String name = cluster.metadata.name.toUpperCase(Locale.US);

            if (name.startsWith(alliance) && name.contains(side) && cluster.ftcPose != null) {
                return cluster;
            }
        }
        return null;
    }

    public void updateTipDetection(boolean isBlue, boolean isAudienceSide) {
        AprilTagClusterDetection hive = findHive(isBlue, isAudienceSide);
        boolean visible = hive != null;
        double bearing = visible ? hive.ftcPose.bearing : 0;

        switch (tipState) {
            case SEARCHING:
            case TIPPED:
                if (!visible || Math.abs(bearing) > LOCK_DEG) {
                    tipTimer.reset();
                } else if (tipTimer.milliseconds() >= LOCK_MS) {
                    tipState = TipState.LOCKED;
                    lastBearing = bearing;
                    tipTimer.reset();
                }
                break;

            case LOCKED:
                if (visible) {
                    lastBearing = bearing;
                    tipTimer.reset();
                } else if (!cameraOk) {
                    tipTimer.reset();               // camera problem, not a tip
                } else if (Math.abs(lastBearing) > EDGE_DEG) {
                    tipState = TipState.SEARCHING;  // we turned away
                    tipTimer.reset();
                } else if (tipTimer.milliseconds() >= LOST_MS) {
                    tipState = TipState.TIPPED;
                    tipCount++;
                    tipTimer.reset();
                }
                break;
        }
    }

    public void resetTipDetection() {
        tipState = TipState.SEARCHING;
        tipTimer.reset();
    }

    public boolean canShoot() {
        return tipState == TipState.LOCKED && cameraOk;
    }

    public boolean hasTipped() {
        return tipState == TipState.TIPPED;
    }

    public TipState getTipState() {
        return tipState;
    }

    public int getTipCount() {
        return tipCount;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addLine("===== WEBCAM =====");
        telemetry.addData("Camera State", visionPortal.getCameraState());
        telemetry.addData("Camera OK", cameraOk);

        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                telemetry.addData("Cluster", cluster.metadata.name);
                telemetry.addData("Tags found %", cluster.percentClusterFound);
                if (cluster.ftcPose != null) {
                    telemetry.addData("Bearing (deg)", "%.1f", cluster.ftcPose.bearing);
                }
            }
        }
    }

    public void close() {
        visionPortal.close();
    }
}
