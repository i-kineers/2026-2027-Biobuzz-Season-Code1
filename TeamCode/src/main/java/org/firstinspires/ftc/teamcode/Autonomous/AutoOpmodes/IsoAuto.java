package org.firstinspires.ftc.teamcode.Autonomous.AutoOpmodes;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Autonomous.Paths.Iso;
import org.firstinspires.ftc.teamcode.Autonomous.Routines.IsoRoutine;
import org.firstinspires.ftc.teamcode.Commands.IntakeCommands;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

@Autonomous(name = "ISO Auto", group = "Autonomous")
public class IsoAuto extends OpMode {

    private Follower follower;
    private Iso iso;
    private IntakeSubsystem intakeSubsystem;
    private IntakeCommands intakeCommands;
    private IsoRoutine routine;
    private Command autoCommand;

    @Override
    public void init() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        iso = new Iso();
        intakeSubsystem = new IntakeSubsystem(hardwareMap);
        intakeCommands = new IntakeCommands(intakeSubsystem);

        follower.setPose(iso.getStartPose());
        follower.update();

        routine = new IsoRoutine(follower, iso, intakeCommands);
        autoCommand = routine.turretIso();

        telemetry.addLine("ISO Auto Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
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
        Scheduler.reset();
        follower.stop();
        follower.update();
    }
}