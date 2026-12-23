package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.math.Pose;

import java.util.concurrent.atomic.AtomicReference;

/** Carries the final autonomous pose to the next Test Teleop in this Robot Controller session. */
public final class AutoPoseHandoff {
    private static final AtomicReference<Pose> pendingPose = new AtomicReference<>();

    private AutoPoseHandoff() {
    }

    public static void clear() {
        pendingPose.set(null);
    }

    public static void save(Pose pose) {
        pendingPose.set(new Pose(pose.x(), pose.y(), pose.heading()));
    }

    public static Pose peek() {
        return pendingPose.get();
    }

    public static Pose consume() {
        return pendingPose.getAndSet(null);
    }
}
