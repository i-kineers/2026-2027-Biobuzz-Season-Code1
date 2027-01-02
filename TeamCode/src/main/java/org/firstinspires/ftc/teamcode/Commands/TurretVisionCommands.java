package org.firstinspires.ftc.teamcode.Commands;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.AimingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.WebcamVisionSubsystem;

import java.util.function.Supplier;

import static com.pedropathing.ivy.commands.Commands.instant;

public class TurretVisionCommands {
    private WebcamVisionSubsystem webcam;
    private TurretSubsystem turret;
    private AimingSubsystem aim;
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

    public Command TurretAim(Supplier<Pose> poseSupplier){
        return Command.build()
                .setStart(() -> {
                    aim.stop();
                    aim.toggle();       // turns auto aim on
                    turret.resetPID();  // clears old PID history, keeps kP, kI, kD
                })
                .setExecute(() -> {
                    aim.update(poseSupplier.get());
                    turret.update();
                })
                .setDone(() -> !aim.isEnabled())
                .setEnd(endCondition -> {
                    turret.stop();
                    aim.stop();
                })
                .requiring(turret);
    }

    public Command stopTurretAim() {
        return instant(() -> aim.stop());
    }
}
