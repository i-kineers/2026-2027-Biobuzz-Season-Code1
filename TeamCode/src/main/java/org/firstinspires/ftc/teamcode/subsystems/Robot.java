package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Robot {

    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
    private final IntakeSubsystem intake;
    private final DriveSubsystem drive;
    private final ShooterSubsystem shooter;
    private final AimingSubsystem aim;
    private final TurretSubsystem turret;
    private boolean targetValid;
    private double distanceToGoal;

    public Robot(HardwareMap hardwareMap, boolean isBlue, double startPoseX, double startPoseY, double heading) {
        intake = new IntakeSubsystem(hardwareMap);
        drive = new DriveSubsystem(hardwareMap, isBlue, startPoseX, startPoseY, heading);
        shooter = new ShooterSubsystem(hardwareMap);
        aim = new AimingSubsystem(null, null, isBlue);
        turret = new TurretSubsystem(hardwareMap, aim);
        turret.stop();
    }

    public void mainLogic(Gamepad gamepad1, Gamepad gamepad2, Telemetry telemetry) {
        if (gamepad1.backWasPressed()) {
            drive.resetHeading();
            aim.resetTracking();
            turret.resetPID();
        }
        drive.drive(gamepad1);

        if (gamepad1.rightBumperWasPressed()) {
            aim.toggle();
        }

        aim.update(drive.getPose());

        targetValid = Double.isFinite(aim.getCombinedTargetHeading()) && Double.isFinite(aim.getRobotHeadingRadians());
        if (aim.isEnabled() && targetValid) {
            turret.update();
        } else {
            turret.stop();
            // Track encoder wraparound even when the servo is off.
            turret.getEncoderAngle();
        }
        distanceToGoal = aim.getDistanceToGoal(drive.getPose());
        shooter.setGoalDistance(distanceToGoal);
        shooter.update(gamepad1, gamepad2, intake);
        displayTelemetry(telemetry);
    }

    public void displayTelemetry(Telemetry driverStationTelemetry) {
        Telemetry telemetry = panels.getWrapper();
        drive.addTelemetry(telemetry);
        telemetry.addData("Distance to goal (in)", "%.2f", distanceToGoal);
        telemetry.addData("Turret auto-aim (GP1 RB)",
                !aim.isEnabled() ? "OFF" : targetValid ? "Tracking" : "No target");
        telemetry.addData("Turret (deg)", "%.1f", turret.getTurretHeading());
        if (aim.isEnabled() && targetValid) {
            telemetry.addData("Target / error (deg)", "%.1f / %.1f",
                    turret.getTargetHeading(), turret.getError());
        }
        intake.addTelemetry(telemetry);
        shooter.addTelemetry(telemetry);
        panels.update(driverStationTelemetry);
    }

    public void stop() {
        turret.stop();
        aim.stop();
        shooter.stop();
        drive.stop();
        intake.stop();
    }
}
