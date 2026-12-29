//package org.firstinspires.ftc.teamcode.Autonomous.Auto;
//
//import com.pedropathing.follower.Follower;
//import com.pedropathing.ivy.Scheduler;
//
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//
//import org.firstinspires.ftc.teamcode.pedro.Constants;
//
//import org.firstinspires.ftc.teamcode.Autonomous.Paths.RedSidePaths;
//import org.firstinspires.ftc.teamcode.Autonomous.Routines.MainPathRountineRed;
//
//import org.firstinspires.ftc.teamcode.subsystems.AutoMasterLogic;
//import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
//import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
//
//
//import static com.pedropathing.ivy.Scheduler.schedule;
//// will not be used
//
//@Autonomous(name = "PathTestAutoTurret", group = "Autonomous")
//public class REDAutoTurret extends OpMode {
//
//    private Follower follower;
//
//    private ShooterSubsystem shooter;
//    private IntakeSubsystem intake;
//
//    private AutoMasterLogic automaster;
//
//    private RedSidePaths paths;
//    private MainPathRountineRed routines;
//
//
//    // =========================
//    // INIT
//    // =========================
//
//    @Override
//    public void init() {
//
//        Scheduler.reset();
//
//        // Initialize follower
//        follower = Constants.create(hardwareMap);
//
//        // Initialize paths
//        paths = new RedSidePaths();
//
//        // Set starting position
//        follower.setPose(paths.start);
//
//        follower.update();
//
//        // Initialize subsystems
//        shooter = new ShooterSubsystem(hardwareMap);
//
//        intake = new IntakeSubsystem(hardwareMap);
//
//        automaster = new AutoMasterLogic(hardwareMap, false);
//
//        // Initialize routines
//        routines = new MainPathRountineRed(
//                follower,
//                shooter,
//                intake,
//                automaster,
//                paths
//        );
//
//    }
//
//
//    // =========================
//    // START
//    // =========================
//
//    @Override
//    public void start() {
//
//        schedule(routines.autoRoutine1());
//
//    }
//
//
//    // =========================
//    // LOOP
//    // =========================
//
//    @Override
//    public void loop() {
//
//        follower.update();
//
//        Scheduler.execute();
//
//        telemetry.addData("X", follower.pose().x());
//
//        telemetry.addData("Y", follower.pose().y());
//
//        telemetry.addData(
//                "Heading",
//                Math.toDegrees(follower.pose().heading())
//        );
//
//        telemetry.addData("Follower Mode", follower.mode());
//
//        telemetry.update();
//
//    }
//
//}
