package org.firstinspires.ftc.teamcode.Autonomous.AutoOpmodes;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Autonomous.Paths.SimpleIso;
import org.firstinspires.ftc.teamcode.Autonomous.Routines.SimpleIsoRoutine;
import org.firstinspires.ftc.teamcode.Commands.IntakeCommands;
import org.firstinspires.ftc.teamcode.Commands.ShootingCommands;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.utils.AutoPoseHandoff;

@Autonomous(name = "Simple ISO Auto", group = "Autonomous")
public class SimpleAuto extends OpMode{
    private Follower follower;
    private IntakeSubsystem intakeSubsystem;
    private ShooterSubsystem shooterSubsystem;
    private Command autoCommand;
    private boolean started;
    private SimpleIso paths;
    private SimpleIsoRoutine routine;
    private boolean doPush = true;
    private boolean scoringSide = true;
    @Override
    public void init() {

        started = false;
        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        intakeSubsystem = new IntakeSubsystem(hardwareMap);
        intakeSubsystem.raiseDeflowerer();
        shooterSubsystem = new ShooterSubsystem(hardwareMap);
        IntakeCommands intakeCommands = new IntakeCommands(intakeSubsystem);
        ShootingCommands shootingCommands = new ShootingCommands(shooterSubsystem, intakeSubsystem);

        routine = new SimpleIsoRoutine(follower, intakeCommands, shootingCommands);
        paths = new SimpleIso();
        follower.setPose(paths.getStartPose());
        follower.update();
    }

    @Override
    public void init_loop() {
        if (gamepad1.aWasPressed()) doPush = !doPush;
        if (gamepad1.bWasPressed()) scoringSide = !scoringSide;

        telemetry.addData("A: Push", doPush ? "ON" : "OFF");
        telemetry.addData("B: Park", scoringSide ? "SCORING SIDE" : "AUDIENCE SIDE");
        telemetry.update();
    }

    @Override
    public void start() {
        AutoPoseHandoff.clear();
        started = true;
        // Built here so it uses the final button choices
        autoCommand = routine.SimpleIso(paths, doPush, scoringSide);
        Scheduler.schedule(autoCommand);
    }
    @Override
    public void loop() {

        follower.update();
        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading",
                Math.toDegrees(follower.pose().heading()));

        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Path Progress",
                follower.completion() * 100);

        telemetry.addData("Auto Running",
                Scheduler.isScheduled(autoCommand));

        telemetry.update();
    }
    @Override
    public void stop() {
        try {
            Scheduler.reset();
            if (shooterSubsystem != null) {
                shooterSubsystem.stop();
            }
            if (intakeSubsystem != null) {
                intakeSubsystem.stop();
            }
            if (follower != null) {
                follower.stop();
                follower.update();
            }
        } finally {
            if (started && follower != null) {
                AutoPoseHandoff.save(follower.pose());
            }
        }
    }
}