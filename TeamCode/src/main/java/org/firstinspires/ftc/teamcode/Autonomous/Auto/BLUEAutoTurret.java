package org.firstinspires.ftc.teamcode.Autonomous.Auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import org.firstinspires.ftc.teamcode.Autonomous.Paths.BlueSidePaths;
import org.firstinspires.ftc.teamcode.Autonomous.Routines.MainPathRountineBlue;

import org.firstinspires.ftc.teamcode.subsystems.AutoMasterLogic;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;


import static com.pedropathing.ivy.Scheduler.schedule;


@Autonomous(name = "PathTestAutoTurretBlue", group = "Autonomous")
public class BLUEAutoTurret extends OpMode {

    private Follower follower;
    public boolean blueSide;

    private ShooterSubsystem shooter;
    private IntakeSubsystem intake;

    private AutoMasterLogic automaster;

    private BlueSidePaths paths;
    private MainPathRountineBlue routines;


    // =========================
    // INIT
    // =========================

    @Override
    public void init() {

        Scheduler.reset();

        // Initialize follower
        follower = Constants.create(hardwareMap);

        // Initialize paths
        paths = new BlueSidePaths();

        // Set starting position
        follower.setPose(paths.start);

        follower.update();

        // Initialize subsystems
        shooter = new ShooterSubsystem(hardwareMap);

        intake = new IntakeSubsystem(hardwareMap);

        automaster = new AutoMasterLogic(hardwareMap, false);

        // Initialize routines
        routines = new MainPathRountineBlue(
                follower,
                shooter,
                intake,
                automaster,
                paths
        );

    }
    // =========================
    // INIT LOOP (before START)
    // =========================

    @Override
    public void init_loop() {

        // X (Square) = blue, B (Circle) = red
        if (gamepad1.x) {
            blueSide = true;
        } else if (gamepad1.b) {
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
