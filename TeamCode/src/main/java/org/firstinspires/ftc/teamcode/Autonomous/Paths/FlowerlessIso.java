package org.firstinspires.ftc.teamcode.Autonomous.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class FlowerlessIso {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(86.898, 133.1052, 90);
    private final Pose gardenIntake = poseFactory.of(136.0824, 135.1257, 0);
    private final Pose gardenIntakeControl1 = poseFactory.of(109.1139, 127.3143, 0);
    private final Pose checkpointStart = poseFactory.of(136.0824, 135.1257, 0);
    private final Pose checkpoint = poseFactory.of(103.4135, 33.5463, 270);
    private final Pose checkpointControl1 = poseFactory.of(114.9325, 52.737, 0);
    private final Pose audienceShotOne = poseFactory.of(82.3528, 6.8744, 270);
    private final Pose audienceShotOneControl1 = poseFactory.of(82.9481, 21.0383, 0);
    private final Pose alliancePollenStart = poseFactory.of(82.3528, 6.8744, 270);
    private final Pose alliancePollen = poseFactory.of(134.1539, 39.1167, 90);
    private final Pose audienceShotTwoStart = poseFactory.of(134.1539, 39.1167, 90);
    private final Pose audienceShotTwo = poseFactory.of(83.1429, 8.4303, 270);
    private final Pose audienceShotTwoControl1 = poseFactory.of(95.6373, 37.8607, 0);
    private final Pose parkStart = poseFactory.of(83.1429, 8.4303, 270);
    private final Pose park = poseFactory.of(132.9128, 25.245, 270);
    private final Pose parkControl1 = poseFactory.of(93.5442, 23.0086, 0);

    public Path gardenIntake() {
        return Paths.curve(start, gardenIntakeControl1, gardenIntake).linear(start, gardenIntake);
    }

    public Path checkpoint() {
        return Paths.curve(checkpointStart, checkpointControl1, checkpoint).linear(checkpointStart, checkpoint);
    }

    public Path audienceShotOne() {
        return Paths.curve(checkpoint, audienceShotOneControl1, audienceShotOne).constant(audienceShotOne);
    }

    public Path alliancePollen() {
        return Paths.line(alliancePollenStart, alliancePollen).linear(alliancePollenStart, alliancePollen);
    }

    public Path audienceShotTwo() {
        return Paths.curve(audienceShotTwoStart, audienceShotTwoControl1, audienceShotTwo).linear(audienceShotTwoStart, audienceShotTwo);
    }

    public Path park() {
        return Paths.curve(parkStart, parkControl1, park).linear(parkStart, park);
    }

    public Pose getStartPose() {
        return start;
    }
}

