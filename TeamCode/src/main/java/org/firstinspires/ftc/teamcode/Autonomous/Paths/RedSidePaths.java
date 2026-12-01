package org.firstinspires.ftc.teamcode.Autonomous.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
// will not be used
public class RedSidePaths {private final PoseFactory poseFactory = PoseFactory.degrees();

    // Starting position
    public final Pose start =
            poseFactory.of(30.8415, 6.9406, 180);

    // Path 1
    private final Pose point1 =
            poseFactory.of(10.3205, 7.962, 180);

    private final Pose point1Control1 =
            poseFactory.of(23.8242, 7.2997, 0);

    // Path 2
    private final Pose point2Start =
            poseFactory.of(10.3205, 7.962, 180);

    private final Pose point2 =
            poseFactory.of(46.4911, 129.6514, 90);

    private final Pose point2Control1 =
            poseFactory.of(23.8445, 101.6002, 0);

    // Path 3
    private final Pose point3Start =
            poseFactory.of(46.4911, 129.6514, 90);

    private final Pose point3 =
            poseFactory.of(14.3121, 45.993, 180);

    private final Pose point3Control1 =
            poseFactory.of(9.1806, 92.4207, 0);

    private final Pose point3Control2 =
            poseFactory.of(52.0247, 44.6783, 0);

    // Path 4
    private final Pose point4Start =
            poseFactory.of(14.3121, 45.993, 180);

    private final Pose point4 =
            poseFactory.of(30.4101, 7.2809, 180);

    private final Pose point4Control1 =
            poseFactory.of(49.4561, 47.761, 0);

    // Path 5
    private final Pose point5Start =
            poseFactory.of(30.4101, 7.2809, 180);

    private final Pose point5 =
            poseFactory.of(11.1433, 95.9682, 180);


    // =========================
    // PATH CREATION
    // =========================

    public final Path path1 =
            Paths.curve(start, point1Control1, point1)
                    .linear(start, point1);

    public final Path path2 =
            Paths.curve(point2Start, point2Control1, point2)
                    .linear(point2Start, point2);

    public final Path path3 =
            Paths.curve(
                    point3Start,
                    point3Control1,
                    point3Control2,
                    point3
            ).linear(point3Start, point3);

    public final Path path4 =
            Paths.curve(point4Start, point4Control1, point4)
                    .linear(point4Start, point4);

    public final Path path5 =
            Paths.line(point5Start, point5)
                    .linear(point5Start, point5);

}
