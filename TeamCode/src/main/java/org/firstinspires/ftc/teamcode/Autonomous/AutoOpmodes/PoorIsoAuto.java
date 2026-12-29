package org.firstinspires.ftc.teamcode.Autonomous.AutoOpmodes;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Autonomous.Paths.PoorIso;
import org.firstinspires.ftc.teamcode.Autonomous.Routines.IsoRoutine;

@Autonomous(name = "Poor ISO Auto", group = "Autonomous")
public class PoorIsoAuto extends IsoAuto {

    @Override
    protected Command configureRoutine(Follower follower, IsoRoutine routine) {
        PoorIso paths = new PoorIso();
        follower.setPose(paths.getStartPose());
        return routine.poorIso(paths);
    }
}
