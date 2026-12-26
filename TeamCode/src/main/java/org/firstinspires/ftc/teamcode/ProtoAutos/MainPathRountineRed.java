//package org.firstinspires.ftc.teamcode.Autonomous.Routines;
//
//import com.pedropathing.follower.Follower;
//import com.pedropathing.ivy.Command;
//
//import org.firstinspires.ftc.teamcode.Autonomous.Paths.RedSidePaths;
//import org.firstinspires.ftc.teamcode.subsystems.AutoMasterLogic;
//import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
//import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
//
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
//// will not be used
//public class MainPathRountineRed {
//    private final Follower follower;
//    private final ShooterSubsystem shooter;
//    private final IntakeSubsystem intake;
//    private AutoMasterLogic Automaster;
//
//    private final RedSidePaths paths;
//
//    public MainPathRountineRed(
//            Follower follower,
//            ShooterSubsystem shooter,
//            IntakeSubsystem intake,
//            AutoMasterLogic automaster,
//            RedSidePaths paths
//    ) {
//        this.follower = follower;
//        this.shooter = shooter;
//        this.intake = intake;
//        this.Automaster = automaster;
//        this.paths = paths;
//    }
//
//
//    // =========================
//    // AUTONOMOUS ROUTINE 1
//    // =========================
//
//    public Command autoRoutine1() {
//
//        return sequential(
//                shooter.autoOPMODEShoot(2000)
//                ,follow(follower, paths.path1),
//                follow(follower, paths.path2),
////                  Once we know that the path is safe for the deflowerer then un comment
////                    Automaster.autoOPMODEIntakeFLOWERShooter(2000,2000),
//                shooter.autoOPMODEShoot(2000),
//                follow(follower, paths.path3),
////                  Once we know that the path is safe for the deflowerer then un comment
////                    intake.autoOPMODEintakeFLOWER(2000),
//                follow(follower, paths.path4),
//                shooter.autoOPMODEShoot(2000),
//                follow(follower, paths.path5)
//        );
//    }
//
//
//    // =========================
//    // AUTONOMOUS ROUTINE 2
//    // =========================
//
//    public Command autoRoutine2() {
//
//        return sequential(
//
//                follow(follower, paths.path1),
//
//                shooter.autoOPMODEShoot(3000),
//
//                follow(follower, paths.path3)
//
//        );
//    }
//}
