package org.firstinspires.ftc.teamcode.Autonomous.Auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import org.firstinspires.ftc.teamcode.Autonomous.Paths.BlueSidePaths;
import org.firstinspires.ftc.teamcode.Autonomous.Routines.MainPathRountineBlue;

import org.firstinspires.ftc.teamcode.subsystems.*;


import static com.pedropathing.ivy.Scheduler.schedule;


@Autonomous(name = "PathTestAutoTurretBlue", group = "Autonomous")
public class BLUEAutoTurret extends OpMode {

    private Follower follower;
    public boolean blueSide;

    private ShooterSubsystem shooter;
    private IntakeSubsystem intake;
    private AutoMasterLogic automaster;

    private VisionSubsystem visionSubsystem;   // new
    private AimingSubsystem aiming;            // new
    private TurretSubsystem turret;            // new

    private BlueSidePaths paths;
    private MainPathRountineBlue routines;

    @Override
    public void init() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        paths = new BlueSidePaths();
        follower.setPose(paths.start);
        follower.update();

        shooter = new ShooterSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        automaster = new AutoMasterLogic(hardwareMap, false);

        visionSubsystem = new VisionSubsystem(hardwareMap);
        aiming = new AimingSubsystem(visionSubsystem,null ,true);   // heading controller is only used
        // for moving robot so null has to be passed in order for the turret only moves
        turret = new TurretSubsystem(hardwareMap, aiming);     // 2-argument constructor

        routines = new MainPathRountineBlue(
                follower,
                shooter,
                intake,
                automaster,
                aiming,
                turret,        // new: add this parameter to the routine's constructor
                paths
        );
    }

    // =========================
    // INIT LOOP (before START)
    // =========================

    @Override
    public void init_loop() {

        // X (Square) = blue, B (Circle) = red
        if (gamepad1.xWasPressed()) {
            blueSide = true;
        } else if (gamepad1.bWasPressed()) {
            blueSide = false;
        }

        telemetry.addData("Alliance", blueSide ? "BLUE" : "RED");

        telemetry.addLine("Gamepad 1: X = Blue, B = Red");

        telemetry.update();

    }

    // =========================
    // START
    // =========================

    @Override
    public void start() {

        schedule(routines.autoRoutine1());

    }


    // =========================
    // LOOP
    // =========================

    @Override
    public void loop() {

        follower.update();

        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());

        telemetry.addData("Y", follower.pose().y());

        telemetry.addData(
                "Heading",
                Math.toDegrees(follower.pose().heading())
        );

        telemetry.addData("Follower Mode", follower.mode());

        telemetry.update();

    }

}
