package org.firstinspires.ftc.teamcode.Autonomous.Routines;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.Autonomous.Paths.FlowerlessIso;
import org.firstinspires.ftc.teamcode.Autonomous.Paths.Iso;
import org.firstinspires.ftc.teamcode.Autonomous.Paths.PoorIso;
import org.firstinspires.ftc.teamcode.Commands.IntakeCommands;
import org.firstinspires.ftc.teamcode.Commands.ShootingCommands;
import org.firstinspires.ftc.teamcode.utils.pathMod;

import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

public class IsoRoutine {

    private static final double MAX_SPIN_UP_SECONDS = 1.5;
    private static final double POOR_ISO_MIN_SPIN_UP_SECONDS = 2.0;
    private static final double POOR_ISO_MAX_SPIN_UP_SECONDS = 3.5;
    private static final double POOR_ISO_TOTAL_SHOT_SECONDS = 5.0;

    private final Follower follower;
    private final pathMod pathModifier;
    private final IntakeCommands intakeCommands;
    private final ShootingCommands shootingCommands;

    public IsoRoutine(Follower follower, IntakeCommands intakeCommands, ShootingCommands shootingCommands) {
        this.follower = follower;
        this.pathModifier = new pathMod(follower);
        this.intakeCommands = intakeCommands;
        this.shootingCommands = shootingCommands;
    }

    public Command turretIso(Iso iso) {
        return sequential(
                shootingCommands.shootWhenReady(3.0, MAX_SPIN_UP_SECONDS),

                parallel(
                        pathModifier.customFollow(iso.gardenIntake(), 0.5, 1, 0.5),
                        sequential(
                                pathModifier.waitUntilPercentage(0.5),
                                intakeCommands.startIntake(1.0)
                        )
                ),

                parallel(
                        follow(follower, iso.gardenToAudienceFlower()),
                        sequential(
                                pathModifier.waitUntilPercentage(0.2),
                                intakeCommands.stopIntake()
                        )
                ),

                shootingCommands.shootWhenReady(3.0, MAX_SPIN_UP_SECONDS),

                intakeCommands.lowerFlower(),

                parallel(
                        pathModifier.customFollow(iso.audienceFlowerIntake(), 0.3),
                        sequential(
                                pathModifier.waitUntilPercentage(0.7),
                                intakeCommands.startIntake(1.0)
                        )
                ),

                parallel(
                        follow(follower, iso.audienceFlowerToNearFlower()),
                        sequential(
                                pathModifier.waitUntilPercentage(0.2),
                                shootingCommands.shootWhenReady(2.0, MAX_SPIN_UP_SECONDS)
                        )
                ),

                intakeCommands.lowerFlower(),

                parallel(
                        pathModifier.customFollow(iso.nearFlowerIntake(), 0.3),
                        sequential(
                                pathModifier.waitUntilPercentage(0.7),
                                intakeCommands.startIntake(1.0)
                        )
                ),

                parallel(
                        follow(follower, iso.nearFlowerToShoot()),
                        sequential(
                                pathModifier.waitUntilPercentage(0.2),
                                shootingCommands.shootWhenReady(3.0, MAX_SPIN_UP_SECONDS)
                        )
                ),

                follow(follower, iso.shootToPark())
        );
    }

    public Command flowerlessIso(FlowerlessIso paths) {
        return sequential(
                shootingCommands.shootWhenReady(3.0, MAX_SPIN_UP_SECONDS),

                parallel(
                        pathModifier.customFollow(paths.gardenIntake(), 0.5, 1.0, 0.5),
                        sequential(
                                pathModifier.waitUntilPercentage(0.5),
                                intakeCommands.startIntake(1.0)
                        )
                ),
                parallel(
                        follow(follower, paths.checkpoint()),
                        sequential(
                                pathModifier.waitUntilPercentage(0.2),
                                intakeCommands.stopIntake()
                        )
                ),
                follow(follower, paths.audienceShotOne()),
                shootingCommands.shootWhenReady(3.0, MAX_SPIN_UP_SECONDS),

                parallel(
                        follow(follower, paths.alliancePollen()),
                        sequential(
                                pathModifier.waitUntilPercentage(0.7),
                                intakeCommands.startIntake(1.0)
                        )
                ),
                parallel(
                        follow(follower, paths.audienceShotTwo()),
                        sequential(
                                pathModifier.waitUntilPercentage(0.2),
                                intakeCommands.stopIntake()
                        )
                ),
                shootingCommands.shootWhenReady(2.0, MAX_SPIN_UP_SECONDS),

                follow(follower, paths.park())
        );
    }

    public Command poorIso(PoorIso paths) {
        return sequential(
                shootingCommands.shootWhenReady(POOR_ISO_TOTAL_SHOT_SECONDS,
                        POOR_ISO_MIN_SPIN_UP_SECONDS, POOR_ISO_MAX_SPIN_UP_SECONDS),

                parallel(
                        pathModifier.customFollow(paths.gardenIntake(), 0.5, 0.5, 0.3),
                        sequential(
                                pathModifier.waitUntilPercentage(0.5),
                                intakeCommands.startIntake(1.0)
                        )
                ),
                parallel(
                        follow(follower, paths.nearAudienceShot()),
                        sequential(
                                pathModifier.waitUntilPercentage(0.3),
                                intakeCommands.stopIntake()
                        )
                ),
                follow(follower, paths.audienceShot()),
                shootingCommands.shootWhenReady(POOR_ISO_TOTAL_SHOT_SECONDS,
                        POOR_ISO_MIN_SPIN_UP_SECONDS, POOR_ISO_MAX_SPIN_UP_SECONDS),

                follow(follower, paths.park())
        );
    }
}
