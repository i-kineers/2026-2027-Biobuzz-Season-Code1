package org.firstinspires.ftc.teamcode.Autonomous.Paths;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class SimpleIso {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose scoringShootStart = poseFactory.of(109.2, 134.5594, 0);
    private final Pose push = poseFactory.of(97.5431, 133.1977, 0);
    private final Pose gardenPathStart = poseFactory.of(97.5431, 133.1977, 0);
    private final Pose gardenPath = poseFactory.of(131.9675, 134.1734, 0);
    private final Pose gardenPathControl1 = poseFactory.of(122.0097, 131.6798, 0);
    private final Pose audienceShootStart = poseFactory.of(131.9675, 134.1734, 0);
    private final Pose audienceShoot = poseFactory.of(80.8185, 11.4671, 0);
    private final Pose audienceShootControl1 = poseFactory.of(61.0419, 117.7933, 0);
    private final Pose audienceShootControl2 = poseFactory.of(84.2041, 73.1628, 0);
    private final Pose parkToggleStart = poseFactory.of(80.8185, 11.4671, 0);
    private final Pose parkToggle = poseFactory.of(131.5827, 45.6776, 0);
    private final Pose parkStart = poseFactory.of(131.5827, 45.6776, 0);
    private final Pose park = poseFactory.of(132.2585, 24.7908, 0);

    public Pose getStartPose() {
        return scoringShootStart;
    }

    public Path push() {
        return Paths.line(scoringShootStart, push).linear(scoringShootStart, push);
    }

    public Path gardenPath(boolean pushed) {
        Pose from = pushed ? gardenPathStart : scoringShootStart;
        return Paths.curve(from, gardenPathControl1, gardenPath).linear(from, gardenPath);
    }

    public Path audienceShoot() {
        return Paths.curve(audienceShootStart, audienceShootControl1, audienceShootControl2, audienceShoot).linear(audienceShootStart, audienceShoot);
    }

    // Scoring side park (upper point)
    public Path parkScoring() {
        return Paths.line(parkToggleStart, parkToggle).linear(parkToggleStart, parkToggle);
    }

    // Audience side park (lower point), straight from the audience shot
    public Path parkAudience() {
        return Paths.line(parkToggleStart, park).linear(parkToggleStart, park);
    }

}