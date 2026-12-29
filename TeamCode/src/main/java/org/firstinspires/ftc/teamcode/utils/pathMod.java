package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.ivy.pedro.PedroCommands.follow;

public class pathMod {

    private final Follower follower;

    public pathMod(Follower follower) {
        this.follower = follower;
    }

    // Normal path following
    public Command customFollow(Path path) {
        return follow(follower, path);
    }

    // Constant speed path following
    public Command customFollow(Path path, double speed) {
        return customFollow(path, 0, speed, speed);
    }

    // Variable speed path following
    public Command customFollow(Path path, double percentage, double initialSpeed, double newSpeed) {

        double[] previousSpeed = new double[1];

        return Command.build()

                .setStart(() -> {
                    previousSpeed[0] = Constants.foresightConfig.maxPathSpeed.get();

                    follower.follow(path);

                    Constants.foresightConfig.maxPathSpeed.set(initialSpeed);
                })

                .setExecute(() -> {
                    double speed = speedAt(percentage, initialSpeed, newSpeed);

                    Constants.foresightConfig.maxPathSpeed.set(speed);
                })

                .setDone(() -> !follower.following())

                .setEnd(condition -> {
                    if (follower.following()) {
                        follower.stop();
                    }

                    Constants.foresightConfig.maxPathSpeed.set(previousSpeed[0]);
                })

                .requiring(follower);
    }

    // Calculate speed based on path completion
    public double speedAt(double percentage, double initialSpeed, double newSpeed) {

        if (follower.completion() >= percentage) {
            return newSpeed;
        }

        return initialSpeed;
    }

    public Command waitUntilPercentage(double percentage) {
        return Command.build()
                .setDone(() -> follower.completion() >= percentage);
    }

    public static Command waitSeconds(double seconds) {

        ElapsedTime timer = new ElapsedTime();

        return Command.build()
                .setStart(() -> timer.reset())
                .setDone(() -> timer.seconds() >= seconds);
    }
}