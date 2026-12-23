package org.firstinspires.ftc.teamcode.Autonomous.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class PoorIso {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(87.1827, 132.2232, 90);
    private final Pose gardenIntakeControl1 = poseFactory.of(90.56, 128.55, 0);
    private final Pose gardenIntake = poseFactory.of(132.42, 134.49, 0);
    private final Pose nearAudienceShot = poseFactory.of(93.4121, 23.0954, 270);
    private final Pose nearAudienceShotControl1 = poseFactory.of(107.78, 112.46, 0);
    private final Pose nearAudienceShotControl2 = poseFactory.of(127.36, 29.52, 0);
    private final Pose audienceShot = poseFactory.of(83.62, 10.31, 270);
    private final Pose audienceShotControl1 = poseFactory.of(85.1128, 17.7366, 0);
    private final Pose park = poseFactory.of(128.2452, 22.8801, 270);
    private final Pose parkControl1 = poseFactory.of(90.4754, 38.3219, 0);

    public Path gardenIntake() {
        return Paths.curve(start, gardenIntakeControl1, gardenIntake)
                .linear(start, gardenIntake);
    }

    public Path nearAudienceShot() {
        return Paths.curve(gardenIntake, nearAudienceShotControl1, nearAudienceShotControl2, nearAudienceShot)
                .linear(gardenIntake, nearAudienceShot);
    }

    public Path audienceShot() {
        return Paths.curve(nearAudienceShot, audienceShotControl1, audienceShot).constant(audienceShot);
    }

    public Path park() {
        return Paths.curve(audienceShot, parkControl1, park).constant(park);
    }

    public Pose getStartPose() {
        return start;
    }
}
