package org.firstinspires.ftc.teamcode.Commands;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.WebcamVisionSubsystem;

public class TurretVisionCommands {
    private WebcamVisionSubsystem webcam;
    public Command detectTips(double seconds, boolean isBlue, boolean isAudienceSide) {

        ElapsedTime timer = new ElapsedTime();

        return Command.build()
                .setStart(() -> {
                    webcam.resetTipDetection();
                    timer.reset();
                })
                .setExecute(() -> {
                    webcam.update();
                    webcam.updateTipDetection(isBlue, isAudienceSide);
                })
                .setDone(() -> webcam.hasTipped() || timer.seconds() >= seconds)
                .requiring(webcam);
    }
}
