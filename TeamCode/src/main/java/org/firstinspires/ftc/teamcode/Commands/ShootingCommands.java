
package org.firstinspires.ftc.teamcode.Commands;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

public class ShootingCommands {

    private static final double SHOT_FEED_POWER = 1.0;

    private final ShooterSubsystem shooterSubsystem;
    private final IntakeSubsystem intakeSubsystem;

    public ShootingCommands(ShooterSubsystem shooterSubsystem, IntakeSubsystem intakeSubsystem) {
        this.shooterSubsystem = shooterSubsystem;
        this.intakeSubsystem = intakeSubsystem;
    }

    // Shoots using one time budget for spinning up and feeding
    public Command shoot(double seconds) {
        return shootWhenReady(seconds, seconds);
    }

    // Spins up the flywheel with the gate closed
    public Command spinUp(double seconds) {
        return runFor(seconds, shooterSubsystem::prepareShot);
    }

    // Holds the lower intake preset with the gate closed
    public Command idle(double seconds) {
        return runFor(seconds, () -> setShooterState(ShooterSubsystem.ShooterState.INTAKING));
    }

    // Feeds once at speed for the rest of the total shot time
    public Command shootWhenReady(double totalSeconds, double maxSpinUpSeconds) {
        return shootWhenReady(totalSeconds, 0.0, maxSpinUpSeconds);
    }

    // Keeps the gate closed until the minimum delay and speed requirement are met
    public Command shootWhenReady(double totalSeconds, double minSpinUpSeconds, double maxSpinUpSeconds) {

        requirePositiveSeconds(totalSeconds);
        requirePositiveSeconds(maxSpinUpSeconds);

        double spinUpDeadline = Math.min(totalSeconds, maxSpinUpSeconds);

        if (!Double.isFinite(minSpinUpSeconds) || minSpinUpSeconds < 0.0
                || minSpinUpSeconds >= spinUpDeadline) {
            throw new IllegalArgumentException("Minimum spin-up must be nonnegative and before the deadline");
        }

        ElapsedTime timer = new ElapsedTime();
        boolean[] feeding = new boolean[1];

        return Command.build()
                .setStart(() -> {
                    feeding[0] = false;
                    intakeSubsystem.stop();
                    intakeSubsystem.raiseDeflowerer();
                    shooterSubsystem.prepareShot();
                    timer.reset();
                })
                .setExecute(() -> {
                    shooterSubsystem.update();

                    double elapsedSeconds = timer.seconds();

                    if (!feeding[0] && elapsedSeconds >= minSpinUpSeconds
                            && elapsedSeconds < spinUpDeadline
                            && shooterSubsystem.isAtTargetSpeed()) {

                        setShooterState(ShooterSubsystem.ShooterState.SHOOTING);

                        intakeSubsystem.setState(IntakeSubsystem.IntakeState.INTAKE, SHOT_FEED_POWER);

                        feeding[0] = true;
                    }
                })
                .setDone(() -> timer.seconds() >= (feeding[0] ? totalSeconds : spinUpDeadline))
                .setEnd(condition -> {
                    intakeSubsystem.stop();
                    shooterSubsystem.stop();
                })
                .requiring(shooterSubsystem, intakeSubsystem);
    }

    public Command stopShooter() {
        return Command.build()
                .setStart(shooterSubsystem::stop)
                .setDone(() -> true)
                .requiring(shooterSubsystem);
    }

    private Command runFor(double seconds, Runnable start) {

        requirePositiveSeconds(seconds);

        ElapsedTime timer = new ElapsedTime();

        return Command.build()
                .setStart(() -> {
                    start.run();
                    timer.reset();
                })
                .setExecute(shooterSubsystem::update)
                .setDone(() -> timer.seconds() >= seconds)
                .setEnd(condition -> shooterSubsystem.stop())
                .requiring(shooterSubsystem);
    }

    private void setShooterState(ShooterSubsystem.ShooterState state) {
        shooterSubsystem.shooterState = state;
        shooterSubsystem.handleShotLogic();
    }

    private static void requirePositiveSeconds(double seconds) {
        if (!Double.isFinite(seconds) || seconds <= 0.0) {
            throw new IllegalArgumentException("Shooter duration must be finite and positive");
        }
    }
    public Command openGate() {
        return Command.build()
                .setStart(shooterSubsystem::openGate)
                .setDone(() -> true);
    }

    public Command closeGate() {
        return Command.build()
                .setStart(shooterSubsystem::closeGate)
                .setDone(() -> true);
    }
}
