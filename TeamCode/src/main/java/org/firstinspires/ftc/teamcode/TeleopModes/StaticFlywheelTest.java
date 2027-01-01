package org.firstinspires.ftc.teamcode.TeleopModes;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.AimingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

@TeleOp(name = "Static Flywheel Test", group = "Calibration")
public class StaticFlywheelTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
        Telemetry display = panels.getWrapper();
        // Read odometry without running any drivetrain control between shots.
        for (String name : new String[]{"flmotor", "frmotor", "blmotor", "brmotor"}) {
            DcMotor motor = hardwareMap.get(DcMotor.class, name);
            motor.setPower(0);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        Localizer localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        Pose start = new Pose(mainTeleop.DEFAULT_START_X, mainTeleop.DEFAULT_START_Y,
                Math.toRadians(mainTeleop.DEFAULT_START_HEADING_DEGREES));
        localizer.setPose(start);
        AimingSubsystem aim = new AimingSubsystem(null, null, true);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        shooter.stop();

        double originalTPS = ShooterSubsystem.SHOOTING_TARGET_TPS;
        double tps = originalTPS;
        boolean enabled = false;
        display.addData("Start (in, in, deg)", "%.1f, %.1f, %.1f",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        display.addLine("RB enables shooter | B stops shooter | RT opens gate and runs intake");
        panels.update(telemetry);
        waitForStart();

        int previousStep = 0;
        try {
            while (opModeIsActive()) {
                // Distance is for telemetry only. The D-pad sets the flywheel speed.
                localizer.update();
                Pose pose = localizer.pose();
                int step = gamepad1.dpad_up ? 50 : gamepad1.dpad_down ? -50
                        : gamepad1.dpad_right ? 10 : gamepad1.dpad_left ? -10 : 0;
                if (step != previousStep) {
                    tps = Math.max(0, tps + step);
                    previousStep = step;
                }
                if (gamepad1.rightBumperWasPressed()) enabled = true;
                if (gamepad1.b || tps == 0) enabled = false;

                if (enabled) shooter.setShootingTargetTPS(tps);
                shooter.updateControls(gamepad1, enabled, intake);

                display.addData("Selected goal", aim.getSelectedGoalName(pose));
                display.addData("Distance to goal (in)", "%.2f", aim.getDistanceToGoal(pose));
                display.addData("Shooter", enabled ? "ON" : "OFF");
                display.addData("Selected TPS", "%.1f", tps);
                display.addData("Active target TPS", "%.1f", shooter.getTargetTPS());
                display.addData("Actual TPS", "%.1f", shooter.getVelocity());
                display.addLine("D-pad up/down +/-50 TPS | right/left +/-10 TPS");
                display.addLine("RB on | B off | RT gate + intake | LT intake | LB reverse");
                panels.update(telemetry);
                idle();
            }
        } finally {
            shooter.stop();
            ShooterSubsystem.SHOOTING_TARGET_TPS = originalTPS;
            intake.stop();
        }
    }
}
