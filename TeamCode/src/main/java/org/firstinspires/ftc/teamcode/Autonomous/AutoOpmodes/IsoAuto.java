package org.firstinspires.ftc.teamcode.Autonomous.AutoOpmodes;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Autonomous.Paths.Iso;
import org.firstinspires.ftc.teamcode.Autonomous.Routines.IsoRoutine;
import org.firstinspires.ftc.teamcode.Commands.IntakeCommands;
import org.firstinspires.ftc.teamcode.Commands.ShootingCommands;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.AimingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.utils.AutoPoseHandoff;

@Autonomous(name = "ISO Auto", group = "Autonomous")
public class IsoAuto extends OpMode {

    private Follower follower;
    private final AimingSubsystem aim = new AimingSubsystem(null, null, true);
    private IntakeSubsystem intakeSubsystem;
    private ShooterSubsystem shooterSubsystem;
    private Command autoCommand;
    private boolean started;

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

        IsoRoutine routine = new IsoRoutine(follower, intakeCommands, shootingCommands);
        autoCommand = configureRoutine(follower, routine);
        follower.update();

        telemetry.addLine("ISO Auto Initialized");
        telemetry.update();
    }

    protected Command configureRoutine(Follower follower, IsoRoutine routine) {
        Iso paths = new Iso();
        follower.setPose(paths.getStartPose());
        return routine.turretIso(paths);
    }

    @Override
    public void start() {
        AutoPoseHandoff.clear();
        started = true;
        Scheduler.schedule(autoCommand);
    }

    @Override
    public void loop() {

        follower.update();
        double distance = aim.getDistanceToGoal(follower.pose());
        shooterSubsystem.setGoalDistance(distance);
        Scheduler.execute();

        telemetry.addData("Distance to goal (in)", "%.2f", distance);
        telemetry.addData("Shooter target (TPS)", shooterSubsystem.getTargetTPS());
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
