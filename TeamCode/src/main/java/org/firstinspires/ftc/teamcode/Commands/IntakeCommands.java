
package org.firstinspires.ftc.teamcode.Commands;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

public class IntakeCommands {

    private final IntakeSubsystem intakeSubsystem;

    public IntakeCommands(IntakeSubsystem intakeSubsystem) {
        this.intakeSubsystem = intakeSubsystem;
    }

    // Intakes for a specified duration
    public Command intake(double power, double seconds) {

        ElapsedTime timer = new ElapsedTime();

        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    intakeSubsystem.setState(IntakeSubsystem.IntakeState.INTAKE, power);
                })
                .setDone(() -> timer.seconds() >= seconds)
                .setEnd(condition -> intakeSubsystem.stop())
                .requiring(intakeSubsystem);
    }

    // Intakes with the deflowerer lowered
    public Command intakeFlower(double power, double seconds) {

        ElapsedTime timer = new ElapsedTime();

        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    intakeSubsystem.setState(IntakeSubsystem.IntakeState.INTAKEFLOWER, power);
                    intakeSubsystem.lowerDeflowerer();
                })
                .setDone(() -> timer.seconds() >= seconds)
                .setEnd(condition -> {
                    intakeSubsystem.stop();
//                    intakeSubsystem.raiseDeflowerer();
                })
                .requiring(intakeSubsystem);
    }

    // Starts intake without automatically stopping
    public Command startIntake(double power) {

        return Command.build()
                .setStart(() ->
                        intakeSubsystem.setState(IntakeSubsystem.IntakeState.INTAKE, power))
                .setDone(() -> true)
                .requiring(intakeSubsystem);
    }

    // Stops intake
    public Command stopIntake() {

        return Command.build()
                .setStart(() -> intakeSubsystem.setState(IntakeSubsystem.IntakeState.IDLE, 0))
                .setDone(() -> true)
                .requiring(intakeSubsystem);
    }

    // Toggles the deflowerer once
    public Command toggleFlower() {

        return Command.build()
                .setStart(() -> intakeSubsystem.toggleDeflowerer())
                .setDone(() -> true)
                .requiring(intakeSubsystem);
    }

    public Command lowerFlower() {

        return Command.build()
                .setStart(() -> intakeSubsystem.lowerDeflowerer())
                .setDone(() -> true)
                .requiring(intakeSubsystem);
    }

    public Command raiseFlower() {

        return Command.build()
                .setStart(() -> intakeSubsystem.raiseDeflowerer())
                .setDone(() -> true)
                .requiring(intakeSubsystem);
    }

    // Outtakes for a specified duration
    public Command outtake(double power, double seconds) {

        ElapsedTime timer = new ElapsedTime();

        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    intakeSubsystem.setState(IntakeSubsystem.IntakeState.OUTTAKE, power);
                })
                .setDone(() -> timer.seconds() >= seconds)
                .setEnd(condition -> intakeSubsystem.stop())
                .requiring(intakeSubsystem);
    }
}
