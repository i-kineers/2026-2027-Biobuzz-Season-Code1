package org.firstinspires.ftc.teamcode.Commands;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

public class IntakeCommands {

    private final IntakeSubsystem intakeSubsystem;

    IntakeCommands(HardwareMap hardwareMap) {
        intakeSubsystem = new IntakeSubsystem(hardwareMap);
    }

    public Command exampleCommand() {
        return Command.build()
                .setStart(() -> {
                    // Runs once at the beginning
                })
                .setExecute(() -> {
                    // Runs every scheduler loop
                })
                .setDone(() -> {
                    // Return true when finished
                    return false;
                })
                .setEnd(endCondition -> {
                    // Runs when the command ends
                });
    }


}
