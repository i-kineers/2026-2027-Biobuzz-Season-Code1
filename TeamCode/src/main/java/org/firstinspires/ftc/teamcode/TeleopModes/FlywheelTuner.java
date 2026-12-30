package org.firstinspires.ftc.teamcode.TeleopModes;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.AimingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

@TeleOp(name = "Flywheel Tuner", group = "Calibration")
public class FlywheelTuner extends LinearOpMode {

    @Override
    public void runOpMode() {
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
        Telemetry tunerTelemetry = panels.getWrapper();
        AimingSubsystem aim = new AimingSubsystem(null, null, true);
        Follower follower = Constants.create(hardwareMap);
        Pose startPose = new Pose(mainTeleop.DEFAULT_START_X, mainTeleop.DEFAULT_START_Y,
                Math.toRadians(mainTeleop.DEFAULT_START_HEADING_DEGREES));
        follower.setPose(startPose);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        // Let PID control the motor throughout tuning; keep the calibrated F values.
        shooter.DANGER_THRESHOLD = 0.0;

        double changeTPS = 20;

        try {
            tunerTelemetry.addData("Start (in, in, deg)", "%.1f, %.1f, %.1f",
                    startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
            tunerTelemetry.addLine("GP1: D-pad Up/Down = P | Right/Left = I | Y/X = D");
            tunerTelemetry.addLine("Start/Options = off/on | RT opens gate at the selected speed");
            tunerTelemetry.addLine("GP1 LB/RB = shooting target -/+20 TPS (minimum 20 TPS)");
            panels.update(telemetry);
            waitForStart();

            while (opModeIsActive()) {
                follower.update();
                Pose pose = follower.pose();
                intake.runIntake(gamepad1, 1);


                if (gamepad1.dpadUpWasPressed()) {
                    shooter.kP += 0.0001;
                }
                if (gamepad1.dpadDownWasPressed()) {
                    shooter.kP = Math.max(0.0, shooter.kP - 0.0001);
                }
                if (gamepad1.dpadRightWasPressed()) {
                    shooter.kI += 0.00001;
                }
                if (gamepad1.dpadLeftWasPressed()) {
                    shooter.kI = Math.max(0.0, shooter.kI - 0.00001);
                }
                if (gamepad1.yWasPressed()) {
                    shooter.kD += 0.000001;
                }
                if (gamepad1.xWasPressed()) {
                    shooter.kD = Math.max(0.0, shooter.kD - 0.000001);
                }
                if (gamepad1.rightBumperWasPressed()) {
                    shooter.setShootingTargetTPS(shooter.SHOOTING_TARGET_TPS + changeTPS);
                }
                if (gamepad1.leftBumperWasPressed()) {
                    shooter.setShootingTargetTPS(Math.max(changeTPS, shooter.SHOOTING_TARGET_TPS - changeTPS));
                }

                shooter.update(gamepad1, gamepad2);

                tunerTelemetry.addData("Shooter state", shooter.getShooterState());
                tunerTelemetry.addData("Selected goal", aim.getSelectedGoalName(pose));
                tunerTelemetry.addData("Distance to goal (in)", "%.2f", aim.getDistanceToGoal(pose));
                tunerTelemetry.addData("P (D-pad Up/Down)", "%.7f", shooter.kP);
                tunerTelemetry.addData("I (D-pad Right/Left)", "%.7f", shooter.kI);
                tunerTelemetry.addData("D (Y/X)", "%.7f", shooter.kD);
                tunerTelemetry.addData("Selected TPS", "%.0f", ShooterSubsystem.SHOOTING_TARGET_TPS);
                tunerTelemetry.addData("Target TPS", "%.0f", shooter.getTargetTPS());
                tunerTelemetry.addData("Actual TPS", "%.0f", shooter.getVelocity());
                shooter.addRecoveryTelemetry(tunerTelemetry);
                tunerTelemetry.addLine("Record P/I/D and copy them into ShooterSubsystem.");
                panels.update(telemetry);
                idle();
            }
        } finally {
            shooter.stop();
        }
    }
}
