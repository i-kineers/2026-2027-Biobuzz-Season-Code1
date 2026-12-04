package org.firstinspires.ftc.teamcode.Autonomous.Routines;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.Autonomous.Paths.Iso;
import org.firstinspires.ftc.teamcode.Autonomous.Paths.PoorIso;
import org.firstinspires.ftc.teamcode.utils.pathMod;
import org.firstinspires.ftc.teamcode.Commands.IntakeCommands;

import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

public class IsoRoutine {

    private final Follower follower;
    private final Iso iso;
    private final pathMod pathModifier;
    private final IntakeCommands intakeCommands;

    public IsoRoutine(Follower follower, Iso iso, IntakeCommands intakeCommands) {
        this.follower = follower;
        this.iso = iso;
        this.pathModifier = new pathMod(follower);
        this.intakeCommands = intakeCommands;
    }

    // THIS ISNT A COMPLETE AUTO THIS ONLY SCRATCHES THE SURFACE OF WHAT IT COULD LOOK LIKE AND DOENST USE SHOOTING YET!
    public Command turretIso() {
        return sequential(
                intakeCommands.outtake(1.0, 3.0),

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

                intakeCommands.outtake(1.0, 3.0),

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
                                intakeCommands.raiseFlower(),
                                intakeCommands.outtake(1, 2)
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
                                intakeCommands.raiseFlower(),
                                intakeCommands.outtake(1, 3)
                        )
                ),

                follow(follower, iso.shootToPark())
        );
    }

    public Command poorIso() {
        PoorIso paths = new PoorIso();
        return sequential(
                intakeCommands.outtake(1.0, 3.0),

                parallel(
                        pathModifier.customFollow(paths.gardenIntake(), 0.5, 1.0, 0.5),
                        sequential(
                                pathModifier.waitUntilPercentage(0.5),
                                intakeCommands.startIntake(1.0)
                        )
                ),
                parallel(
                        follow(follower, paths.audienceShotOne()),
                        sequential(
                                pathModifier.waitUntilPercentage(0.2),
                                intakeCommands.stopIntake()
                        )
                ),
                intakeCommands.outtake(1.0, 3.0),

                parallel(
                        pathModifier.customFollow(paths.audienceFlower(), 0.3),
                        sequential(
                                pathModifier.waitUntilPercentage(0.4),
                                intakeCommands.lowerFlower(),
                                pathModifier.waitUntilPercentage(0.7),
                                intakeCommands.startIntake(1.0)
                        )
                ),
                parallel(
                        follow(follower, paths.audienceShotTwo()),
                        sequential(
                                pathModifier.waitUntilPercentage(0.4),
                                intakeCommands.raiseFlower(),
                                intakeCommands.stopIntake()
                        )
                ),
                intakeCommands.outtake(1.0, 2.0),

                follow(follower, paths.shotToNearFlower()),
                intakeCommands.lowerFlower(),
                parallel(
                        pathModifier.customFollow(paths.intakeNearFlower(), 0.3),
                        sequential(
                                pathModifier.waitUntilPercentage(0.7),
                                intakeCommands.startIntake(1.0)
                        )
                ),
                parallel(
                        follow(follower, paths.finalShot()),
                        sequential(
                                pathModifier.waitUntilPercentage(0.2),
                                intakeCommands.raiseFlower(),
                                intakeCommands.stopIntake()
                        )
                ),
                intakeCommands.outtake(1.0, 3.0),

                follow(follower, paths.park())
        );
    }
}
