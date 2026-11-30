package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.follower.Follower;

public class pathMod {

    private final Follower follower;

    public pathMod(Follower follower) {
        this.follower = follower;
    }

    // Custom function that sets the speed of the robot at certain percentages throughout the path
    public double speedAt(double percentage, double initialSpeed, double newSpeed) {

        if (follower.completion() >= percentage) {
            return newSpeed;
        }

        return initialSpeed;
    }
}