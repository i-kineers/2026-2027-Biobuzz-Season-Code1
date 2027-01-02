package org.firstinspires.ftc.teamcode.Autonomous.AutoOpmodes;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Autonomous.Paths.Fulliso;

import org.firstinspires.ftc.teamcode.Autonomous.Routines.FullisoRoutine;

import org.firstinspires.ftc.teamcode.Commands.IntakeCommands;
import org.firstinspires.ftc.teamcode.Commands.ShootingCommands;
import org.firstinspires.ftc.teamcode.Commands.TurretVisionCommands;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.utils.AutoPoseHandoff;

@Autonomous(name = "Full ISO Auto", group = "Autonomous")
public class FullIsoAuto extends OpMode{
    private Follower follower;
    private IntakeSubsystem intakeSubsystem;
    private ShooterSubsystem shooterSubsystem;
    private WebcamVisionSubsystem webcamVisionSubsystem;
    private TurretSubsystem turret;
    private AimingSubsystem aim;
    private Command autoCommand;
    private boolean started;
    private Fulliso paths;
    private FullisoRoutine routine;
    private boolean isBlue = true;
    private boolean isAudienceSide = true;

    @Override
    public void init() {

        started = false;
        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        intakeSubsystem = new IntakeSubsystem(hardwareMap);
        intakeSubsystem.raiseDeflowerer();
        shooterSubsystem = new ShooterSubsystem(hardwareMap);
        webcamVisionSubsystem = new WebcamVisionSubsystem(hardwareMap);
        turret = new TurretSubsystem(hardwareMap, aim);
        aim = new AimingSubsystem(null, null, isBlue);
        IntakeCommands intakeCommands = new IntakeCommands(intakeSubsystem);
        ShootingCommands shootingCommands = new ShootingCommands(shooterSubsystem, intakeSubsystem);
        TurretVisionCommands turretVisionCommands = new TurretVisionCommands();

        routine = new FullisoRoutine(follower, intakeCommands, shootingCommands, turretVisionCommands);
        paths = new Fulliso();
        follower.setPose(paths.getStartPose());
        follower.update();
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpadLeftWasPressed())  isBlue = true;
        if (gamepad1.dpadRightWasPressed()) isBlue = false;

        if (gamepad1.dpadUpWasPressed())    isAudienceSide = true;
        if (gamepad1.dpadDownWasPressed())  isAudienceSide = false;

        telemetry.addLine("D-pad left/right: alliance, up/down: side");
        telemetry.addData("Alliance", isBlue ? "BLUE" : "RED");
        telemetry.addData("Side", isAudienceSide ? "AUDIENCE" : "SCORING");
        telemetry.update();
    }
    @Override
    public void start() {
        AutoPoseHandoff.clear();
        started = true;
        // Built here so it uses the final button choices
        autoCommand = routine.Fulliso(paths, isBlue, isAudienceSide);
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