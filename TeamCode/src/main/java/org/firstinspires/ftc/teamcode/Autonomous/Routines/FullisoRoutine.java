package org.firstinspires.ftc.teamcode.Autonomous.Routines;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import org.firstinspires.ftc.teamcode.Autonomous.Paths.Fulliso;
import org.firstinspires.ftc.teamcode.Autonomous.Paths.SimpleIso;
import org.firstinspires.ftc.teamcode.Commands.IntakeCommands;
import org.firstinspires.ftc.teamcode.Commands.ShootingCommands;
import org.firstinspires.ftc.teamcode.utils.pathMod;

import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

public class FullisoRoutine {
    private static final double MAX_SPIN_UP_SECONDS = 1.5;

    private final Follower follower;
    private final pathMod pathModifier;
    private final IntakeCommands intakeCommands;
    private final ShootingCommands shootingCommands;

    public FullisoRoutine(Follower follower, IntakeCommands intakeCommands, ShootingCommands shootingCommands) {
        this.follower = follower;
        this.pathModifier = new pathMod(follower);
        this.intakeCommands = intakeCommands;
        this.shootingCommands = shootingCommands;
    }

    public Command Fulliso(Fulliso FullIso){
        return parallel(
                shootingCommands.spinUp(30),
                parallel(
                      pathModifier.customFollow(FullIso.gardenIntake(), 50, 1, 0.5),
                        sequential(
                                pathModifier.waitUntilPercentage(0.5),
                                intakeCommands.intake(0.8, 1.5)
                        )
                ),
                parallel(
                        pathModifier.customFollow(FullIso.audienceShoot(), 90, 1, 0.5),
                        sequential(
                                pathModifier.waitUntilPercentage(0.9),
                                shootingCommands.openGate()
                        )
                ),
                parallel(
                        pathModifier.customFollow(FullIso.audienceFlower(), 20, 1, 0.2),
                        sequential(
                                pathModifier.waitUntilPercentage(0.2),
                                parallel(
                                        intakeCommands.intakeFlower(0.8,3 ),
                                        shootingCommands.openGate()
                                ),
                                pathModifier.waitUntilPercentage(0.9),
                                shootingCommands.closeGate()
                        )
                ),
                parallel(
                        pathModifier.customFollow(FullIso.middleFlower(),80,1, 0.2),
                        sequential(
                                pathModifier.waitUntilPercentage(0.2),
                                intakeCommands.raiseFlower(),
                                pathModifier.waitUntilPercentage(0.8),
                                intakeCommands.intakeFlower(0.8,3)
                        )
                ),
                parallel(
                        pathModifier.customFollow(FullIso.scoringSideShoot()),
                        sequential(
                                pathModifier.waitUntilPercentage(0.2),
                                intakeCommands.raiseFlower(),
                                pathModifier.waitUntilPercentage(0.8),
                                shootingCommands.openGate()
                        )
                ),
                pathModifier.customFollow(FullIso.park())
        );
    }

}