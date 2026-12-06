package org.firstinspires.ftc.teamcode.Autonomous.AutoOpmodes;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Autonomous.Paths.FlowerlessIso;
import org.firstinspires.ftc.teamcode.Autonomous.Routines.IsoRoutine;

@Autonomous(name = "Flowerless ISO Auto", group = "Autonomous")
public class FlowerlessIsoAuto extends IsoAuto {

    @Override
    protected Command configureRoutine(Follower follower, IsoRoutine routine) {
        FlowerlessIso paths = new FlowerlessIso();
        follower.setPose(paths.getStartPose());
        return routine.flowerlessIso(paths);
    }
}
