package org.firstinspires.ftc.teamcode.Autonomous.Routines;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import org.firstinspires.ftc.teamcode.Autonomous.Paths.Fulliso;
import org.firstinspires.ftc.teamcode.Commands.IntakeCommands;
import org.firstinspires.ftc.teamcode.Commands.ShootingCommands;
import org.firstinspires.ftc.teamcode.Commands.TurretVisionCommands;
import org.firstinspires.ftc.teamcode.utils.pathMod;

import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

public class FullisoRoutine {

    private final Follower follower;
    private final pathMod pathModifier;
    private final IntakeCommands intakeCommands;
    private final ShootingCommands shootingCommands;
    private final TurretVisionCommands turretVisionCommands;

    public FullisoRoutine(Follower follower, IntakeCommands intakeCommands, ShootingCommands shootingCommands,TurretVisionCommands turretVisionCommands ) {
        this.follower = follower;
        this.pathModifier = new pathMod(follower);
        this.intakeCommands = intakeCommands;
        this.shootingCommands = shootingCommands;
        this.turretVisionCommands = turretVisionCommands;
    }

    public Command Fulliso(Fulliso FullIso, boolean isBlue, boolean isAudienceSide){
        return parallel(
                shootingCommands.spinUp(30),
                turretVisionCommands.TurretAim(follower::pose),
                sequential(
                sequential(
                        shootingCommands.openGate(),
//                        turretVisionCommands.detectTips(3.0, isBlue, !isAudienceSide),
                        pathModifier.waitSeconds(2),
                        shootingCommands.closeGate()
                ),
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
                                parallel(
                                        shootingCommands.openGate(),
//                                        turretVisionCommands.detectTips(1.0, isBlue, isAudienceSide)
                                        pathModifier.waitSeconds(1)
                                )
                        )
                ),
                parallel(
                        pathModifier.customFollow(FullIso.audienceFlower(), 20, 1, 0.2),
                        sequential(
                                pathModifier.waitUntilPercentage(0.2),
                                parallel(
                                        intakeCommands.intakeFlower(0.8,3 ),
                                        shootingCommands.openGate(),
//                                        turretVisionCommands.detectTips(1.0, isBlue, isAudienceSide)
                                        pathModifier.waitSeconds(1)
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
                                parallel(
                                        shootingCommands.openGate(),
//                                        turretVisionCommands.detectTips(1.0, isBlue, !isAudienceSide)
                                        pathModifier.waitSeconds(1)
                                )

                        )
                ),
                pathModifier.customFollow(FullIso.park()),
                turretVisionCommands.stopTurretAim()
                )
        );
    }

}