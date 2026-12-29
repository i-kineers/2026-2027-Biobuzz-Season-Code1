package org.firstinspires.ftc.teamcode.Autonomous.Routines;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import org.firstinspires.ftc.teamcode.Autonomous.Paths.SimpleIso;
import org.firstinspires.ftc.teamcode.Commands.IntakeCommands;
import org.firstinspires.ftc.teamcode.Commands.ShootingCommands;
import org.firstinspires.ftc.teamcode.utils.pathMod;

import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

public class SimpleIsoRoutine {
    private static final double MAX_SPIN_UP_SECONDS = 1.5;
    private static final double POOR_ISO_MIN_SPIN_UP_SECONDS = 2.0;
    private static final double POOR_ISO_MAX_SPIN_UP_SECONDS = 3.5;
    private static final double POOR_ISO_TOTAL_SHOT_SECONDS = 5.0;

    private final Follower follower;
    private final pathMod pathModifier;
    private final IntakeCommands intakeCommands;
    private final ShootingCommands shootingCommands;

    public SimpleIsoRoutine(Follower follower, IntakeCommands intakeCommands, ShootingCommands shootingCommands) {
        this.follower = follower;
        this.pathModifier = new pathMod(follower);
        this.intakeCommands = intakeCommands;
        this.shootingCommands = shootingCommands;
    }

    public Command SimpleIso(SimpleIso simpleIso, boolean doPush, boolean scoringSide){
        // A command that finishes immediately stands in when Push is off
        Command pushStep = doPush
                ? pathModifier.customFollow(simpleIso.push())
                : Command.build().setDone(() -> true);

        return sequential(
                shootingCommands.shootWhenReady(3, MAX_SPIN_UP_SECONDS),
                pushStep,
                parallel(
                        pathModifier.customFollow(simpleIso.gardenPath(doPush), 50, 1, 0.5 ),
                        sequential(
                                pathModifier.waitUntilPercentage(0.5),
                                intakeCommands.startIntake(0.8)
                        )
                ),
                parallel(
                        pathModifier.customFollow(simpleIso.audienceShoot(), 90, 1, 0.5),
                        sequential(
                                pathModifier.waitUntilPercentage(0.1),
                                intakeCommands.stopIntake(),
                                pathModifier.waitUntilPercentage(0.9),
                                shootingCommands.shootWhenReady(3,MAX_SPIN_UP_SECONDS)
                        )
                ),
                pathModifier.customFollow(
                        scoringSide ? simpleIso.parkScoring() : simpleIso.parkAudience())

        );
    }

}