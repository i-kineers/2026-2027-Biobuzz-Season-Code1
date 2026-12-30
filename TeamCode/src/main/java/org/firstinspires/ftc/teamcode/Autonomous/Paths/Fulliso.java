package org.firstinspires.ftc.teamcode.Autonomous.Paths;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class Fulliso {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(110.6585, 134.5594, 0);
    private final Pose gardenIntake = poseFactory.of(131.1795, 133.538, 0);
    private final Pose gardenIntakeControl1 = poseFactory.of(117.6758, 134.2003, 0);
    private final Pose audienceShootStart = poseFactory.of(131.1795, 133.538, 0);
    private final Pose audienceShoot = poseFactory.of(94.675, 18.1931, 270);
    private final Pose audienceShootControl1 = poseFactory.of(84.0963, 108.688, 0);
    private final Pose audienceShootControl2 = poseFactory.of(138.4547, 0, 0);
    private final Pose audienceShootControl3 = poseFactory.of(93.2487, 50.0577, 0);
    private final Pose audienceFlowerStart = poseFactory.of(94.675, 18.1931, 270);
    private final Pose audienceFlower = poseFactory.of(94.8197, 12.9391, 270);
    private final Pose middleFlowerStart = poseFactory.of(94.8197, 12.9391, 270);
    private final Pose middleFlower = poseFactory.of(127.1879, 95.507, 0);
    private final Pose middleFlowerControl1 = poseFactory.of(90.9129, 52.2516, 0);
    private final Pose middleFlowerControl2 = poseFactory.of(141.5, 2.6554, 0);
    private final Pose middleFlowerControl3 = poseFactory.of(84.1456, 104.6566, 0);
    private final Pose scoringSideShootStart = poseFactory.of(127.1879, 95.507, 0);
    private final Pose scoringSideShoot = poseFactory.of(110.7559, 128.8764, 45);
    private final Pose scoringSideShootControl1 = poseFactory.of(92.0439, 93.739, 0);
    private final Pose parkStart = poseFactory.of(110.7559, 128.8764, 45);
    private final Pose park = poseFactory.of(130.3567, 45.5318, 0);
    public Pose getStartPose() {
        return start;
    }
    public Path gardenIntake() {
        return Paths.curve(start, gardenIntakeControl1, gardenIntake).linear(start, gardenIntake);
    }

    public Path audienceShoot() {
        return Paths.curve(audienceShootStart, audienceShootControl1, audienceShootControl2, audienceShootControl3, audienceShoot).linear(audienceShootStart, audienceShoot);
    }

    public Path audienceFlower() {
        return Paths.line(audienceFlowerStart, audienceFlower).linear(audienceFlowerStart, audienceFlower);
    }

    public Path middleFlower() {
        return Paths.curve(middleFlowerStart, middleFlowerControl1, middleFlowerControl2, middleFlowerControl3, middleFlower).linear(middleFlowerStart, middleFlower);
    }

    public Path scoringSideShoot() {
        return Paths.curve(scoringSideShootStart, scoringSideShootControl1, scoringSideShoot).linear(scoringSideShootStart, scoringSideShoot);
    }

    public Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }
}
