package org.firstinspires.ftc.teamcode.TeleopModes;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.AimingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@TeleOp(name = "Turret Odometry Test", group = "Tuning")
public class TurretOdometryTest extends OpMode {
    private Follower follower;
    private AimingSubsystem aim;
    private TurretSubsystem turret;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(mainTeleop.DEFAULT_START_X, mainTeleop.DEFAULT_START_Y,
                Math.toRadians(mainTeleop.DEFAULT_START_HEADING_DEGREES)));
        aim = new AimingSubsystem(null, null, true);
        turret = new TurretSubsystem(hardwareMap, aim);
        turret.stop();
        telemetry.addLine("Turret zero is straight back at INIT. Hold GP1 RB to track.");
        telemetry.addData("Start (in, in, deg)", "%.1f, %.1f, %.1f",
                mainTeleop.DEFAULT_START_X, mainTeleop.DEFAULT_START_Y,
                mainTeleop.DEFAULT_START_HEADING_DEGREES);
    }

    @Override
    public void loop() {
        follower.manual(ManualDrive.fieldCentric(0.3 * gamepad1.left_stick_y,
                0.3 * gamepad1.left_stick_x, -0.3 * gamepad1.right_stick_x,
                follower.pose().heading()));
        follower.update();
        Pose pose = follower.pose();
        aim.update(pose);
        boolean valid = Double.isFinite(aim.getCombinedTargetHeading())
                && Double.isFinite(pose.heading());
        if (gamepad1.right_bumper && valid) {
            turret.update();
            telemetry.addData("Target / error (deg)", "%.1f / %.1f",
                    turret.getTargetHeading(), turret.getError());
        } else {
            turret.stop();
            turret.getEncoderAngle();
        }
        telemetry.addData("Tracking", !valid ? "No target" : gamepad1.right_bumper ? "ON" : "Hold RB");
        telemetry.addData("Pose (in, in, deg)", "%.1f, %.1f, %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Turret (deg)", "%.1f", turret.getTurretHeading());
        telemetry.addData("Power", "%.2f", turret.getPower());
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop();
        }
    }
}
