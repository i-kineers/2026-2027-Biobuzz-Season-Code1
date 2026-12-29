//package org.firstinspires.ftc.teamcode.Autonomous.Routines;
//
//import com.pedropathing.follower.Follower;
//import com.pedropathing.ivy.Command; // use the same Command import as your other routines
//import com.pedropathing.math.Pose;
//
//import org.firstinspires.ftc.teamcode.Autonomous.Paths.BlueSidePaths;
//import org.firstinspires.ftc.teamcode.subsystems.*;
//
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
//import static com.pedropathing.ivy.groups.Groups.sequential;
//
///**
// * Routine for the no-turret robot: aiming turns the whole drivetrain.
// * I have not seen your original MainPathRountineBlue, so autoRoutine1() is a skeleton:
// * paste your path/shoot/intake commands where marked.
// */
//public class MainPathRoutineBlueNoturret {
//
//    private final Follower follower;
//    private final ShooterSubsystem shooter;
//    private final IntakeSubsystem intake;
//    private final AutoMasterLogic automaster;
//    private final ProtoAimingSubsystem aiming;
//    private final BlueSidePaths paths;
//
//    public MainPathRoutineBlueNoturret(Follower follower,
//                                       ShooterSubsystem shooter,
//                                       IntakeSubsystem intake,
//                                       AutoMasterLogic automaster,
//                                       ProtoAimingSubsystem aiming,
//                                       BlueSidePaths paths) {
//        this.follower = follower;
//        this.shooter = shooter;
//        this.intake = intake;
//        this.automaster = automaster;
//        this.aiming = aiming;
//        this.paths = paths;
//    }
//
//    /** Turns the whole robot toward the goal (AprilTags + odometry), then stops turning. */
//    public Command aimAtGoal(long timeoutMs) {
//        // Turn rate is now computed inside ProtoAimingSubsystem, so no angular velocity supplier is needed.
//        return aiming.autoOPMODEAim(
//                timeoutMs,
//                follower::pose,                           // pose supplier
//                turn -> follower.manual(0, 0, turn)       // Pedro 3: manual(forward, lateral, turn), robot-centric
//        );
//    }
//
//    /** Turns the whole robot by sending the target heading to the follower (no turn power). */
//    public Command aimAtGoalHeading(long timeoutMs) {
//        return aiming.autoOPMODEAimHeading(
//                timeoutMs,
//                follower::pose,      // pose supplier
//                // Pedro 3: hold the CURRENT x/y but at the target heading, so the robot turns in place
//                heading -> follower.hold(new Pose(follower.pose().x(), follower.pose().y(), heading))
//        );
//    }
//
//    public Command autoRoutine1() {
//        return sequential (
//                aimAtGoalHeading(500),
//                shooter.autoOPMODEShoot(2000)
//                ,follow(follower, paths.path1),
//                follow(follower, paths.path2),
////                  Once we know that the path is safe for the deflowerer then un comment
////                    Automaster.autoOPMODEIntakeFLOWERShooter(2000,2000),
//                        aimAtGoalHeading(500),
//                shooter.autoOPMODEShoot(2000),
//                follow(follower, paths.path3),
////                  Once we know that the path is safe for the deflowerer then un comment
////                    intake.autoOPMODEintakeFLOWER(2000),
//                follow(follower, paths.path4),
//                        aimAtGoalHeading(500),
//                shooter.autoOPMODEShoot(2000),
//                follow(follower, paths.path5)
//        );
//    }
//}