package org.firstinspires.ftc.teamcode.Autonomous.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class Iso {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(87.3104, 133.1096, 90);
    private final Pose point1 = poseFactory.of(133.2874, 134.258, 0);
    private final Pose point1Control1 = poseFactory.of(105.0232, 125.9055, 0);
    private final Pose point2Start = poseFactory.of(133.2874, 134.258, 0);
    private final Pose point2 = poseFactory.of(93.9816, 20.0232, 270);
    private final Pose point2Control1 = poseFactory.of(113.9051, 24.8838, 0);
    private final Pose point3 = poseFactory.of(94.4638, 10.8439, 270);
    private final Pose point4Start = poseFactory.of(94.4638, 10.8439, 270);
    private final Pose point4 = poseFactory.of(122.6912, 93.5766, 0);
    private final Pose point4Control1 = poseFactory.of(119.2621, 60.0278, 0);
    private final Pose point5 = poseFactory.of(130.4363, 94.4685, 0);
    private final Pose point6 = poseFactory.of(107.0914, 114.095, -80.0049);
    private final Pose point6Control1 = poseFactory.of(110.9858, 91.9977, 0);
    private final Pose point7 = poseFactory.of(129.637, 44.7724, -71.984);

    public Path gardenIntake() {
        return Paths.curve(start, point1Control1, point1).linear(start, point1);
    }

    public Path gardenToAudienceFlower() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path audienceFlowerIntake() {
        return Paths.line(point2, point3).constant(point3);
    }

    public Path audienceFlowerToNearFlower() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path nearFlowerIntake() {
        return Paths.line(point4, point5).constant(point5);
    }

    public Path nearFlowerToShoot() {
        return Paths.curve(point5, point6Control1, point6).reverseTangent();
    }

    public Path shootToPark() {
        return Paths.line(point6, point7).tangent();
    }

    public Pose getStartPose() {
        return start;
    }
}
