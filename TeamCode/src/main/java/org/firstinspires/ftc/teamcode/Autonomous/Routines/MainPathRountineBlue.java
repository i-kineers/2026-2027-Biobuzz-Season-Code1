//package org.firstinspires.ftc.teamcode.Autonomous.Routines;
//
//import com.pedropathing.follower.Follower;
//import com.pedropathing.ivy.Command;
//
//import org.firstinspires.ftc.teamcode.Autonomous.Paths.BlueSidePaths;
//import org.firstinspires.ftc.teamcode.subsystems.*;
//
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
//
//public class MainPathRountineBlue {
//    private final Follower follower;
//    private final ShooterSubsystem shooter;
//    private final IntakeSubsystem intake;
//    private AutoMasterLogic Automaster;
//    private AimingSubsystem aiming;
//    private final TurretSubsystem turret;
//
//    private final BlueSidePaths paths;
//
//    public MainPathRountineBlue(
//            Follower follower,
//            ShooterSubsystem shooter,
//            IntakeSubsystem intake,
//            AutoMasterLogic automaster,
//            AimingSubsystem aiming,
//            TurretSubsystem turret,
//            BlueSidePaths paths
//    ) {
//        this.follower = follower;
//        this.shooter = shooter;
//        this.intake = intake;
//        this.Automaster = automaster;
//        this.aiming = aiming;
//        this.turret = turret;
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
//                aiming.autoOPMODETurretAim(100,follower::pose, turret),
//                shooter.autoOPMODEShoot(2000)
//                ,follow(follower, paths.path1),
//                follow(follower, paths.path2),
////                  Once we know that the path is safe for the deflowerer then un comment
////                    Automaster.autoOPMODEIntakeFLOWERShooter(2000,2000),
//                aiming.autoOPMODETurretAim(100,follower::pose, turret),
//                shooter.autoOPMODEShoot(2000),
//                follow(follower, paths.path3),
////                  Once we know that the path is safe for the deflowerer then un comment
////                    intake.autoOPMODEintakeFLOWER(2000),
//                follow(follower, paths.path4),
//                aiming.autoOPMODETurretAim(100,follower::pose, turret),
//                shooter.autoOPMODEShoot(2000),
//                follow(follower, paths.path5)
//        );
//    }
//
//
//    // =========================
//    // AUTONOMOUS ROUTINE 2 IF NEEDED FOR SYMBIOTIC OR ETC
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
