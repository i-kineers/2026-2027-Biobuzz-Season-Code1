package org.firstinspires.ftc.teamcode.Autonomous.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class PoorIso {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(84.662, 134.2446, 90);
    private final Pose gardenIntake = poseFactory.of(133.7919, 134.7625, 0);
    private final Pose gardenIntakeControl1 = poseFactory.of(105.4015, 129.3106, 0);
    private final Pose audienceShotOneStart = poseFactory.of(133.7919, 134.7625, 0);
    private final Pose audienceShotOne = poseFactory.of(80.8657, 7.5379, 270);
    private final Pose audienceShotOneControl1 = poseFactory.of(113.9051, 24.8838, 0);
    private final Pose audienceFlower = poseFactory.of(94.59, 10.8439, 270);
    private final Pose audienceFlowerControl1 = poseFactory.of(89.6344, 40.8278, 0);
    private final Pose audienceShotTwo = poseFactory.of(80.9691, 7.768, 270);
    private final Pose audienceShotTwoControl1 = poseFactory.of(90.7168, 40.2523, 0);
    private final Pose shotToNearFlowerStart = poseFactory.of(80.9691, 7.768, 270);
    private final Pose shotToNearFlower = poseFactory.of(122.6912, 93.5766, 0);
    private final Pose shotToNearFlowerControl1 = poseFactory.of(119.2621, 60.0278, 0);
    private final Pose intakeNearFlower = poseFactory.of(130.4363, 94.4685, 0);
    private final Pose finalShotStart = poseFactory.of(130.4363, 94.4685, 0);
    private final Pose finalShot = poseFactory.of(83.8864, 133.6426, 90);
    private final Pose finalShotControl1 = poseFactory.of(110.9858, 91.9977, 0);
    private final Pose park = poseFactory.of(129.637, 44.7724, 90);

    public Path gardenIntake() {
        return Paths.curve(start, gardenIntakeControl1, gardenIntake).linear(start, gardenIntake);
    }

    public Path audienceShotOne() {
        return Paths.curve(audienceShotOneStart, audienceShotOneControl1, audienceShotOne).linear(audienceShotOneStart, audienceShotOne);
    }

    public Path audienceFlower() {
        return Paths.curve(audienceShotOne, audienceFlowerControl1, audienceFlower).constant(audienceFlower);
    }

    public Path audienceShotTwo() {
        return Paths.curve(audienceFlower, audienceShotTwoControl1, audienceShotTwo).constant(audienceShotTwo);
    }

    public Path shotToNearFlower() {
        return Paths.curve(shotToNearFlowerStart, shotToNearFlowerControl1, shotToNearFlower).linear(shotToNearFlowerStart, shotToNearFlower);
    }

    public Path intakeNearFlower() {
        return Paths.line(shotToNearFlower, intakeNearFlower).constant(intakeNearFlower);
    }

    public Path finalShot() {
        return Paths.curve(finalShotStart, finalShotControl1, finalShot).linear(finalShotStart, finalShot);
    }

    public Path park() {
        return Paths.line(finalShot, park).constant(park);
    }
}
