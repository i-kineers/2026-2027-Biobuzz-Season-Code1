package org.firstinspires.ftc.teamcode.Autonomous.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class BlueSidePaths {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Starting position
    public final Pose start =
            poseFactory.of(110.6585, 134.5594, 0);

    // Path 1
    private final Pose point1 =
            poseFactory.of(131.1795, 133.538, 0);

    private final Pose point1Control1 =
            poseFactory.of(117.6758, 134.2003, 0);

    // Path 2
    private final Pose point2Start =
            poseFactory.of(131.1795, 133.538, 0);

    private final Pose point2 =
            poseFactory.of(95.0089, 11.8486, 270);

    private final Pose point2Control1 =
            poseFactory.of(117.6555, 39.8998, 0);

    // Path 3
    private final Pose point3Start =
            poseFactory.of(95.0089, 11.8486, 270);

    private final Pose point3 =
            poseFactory.of(127.1879, 95.507, 0);

    private final Pose point3Control1 =
            poseFactory.of(132.3194, 49.0793, 0);

    private final Pose point3Control2 =
            poseFactory.of(89.4753, 96.8217, 0);

    // Path 4
    private final Pose point4Start =
            poseFactory.of(127.1879, 95.507, 0);

    private final Pose point4 =
            poseFactory.of(111.0899, 134.2191, 0);

    private final Pose point4Control1 =
            poseFactory.of(92.0439, 93.739, 0);

    // Path 5
    private final Pose point5Start =
            poseFactory.of(111.0899, 134.2191, 0);

    private final Pose point5 =
            poseFactory.of(130.3567, 45.5318, 0);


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
