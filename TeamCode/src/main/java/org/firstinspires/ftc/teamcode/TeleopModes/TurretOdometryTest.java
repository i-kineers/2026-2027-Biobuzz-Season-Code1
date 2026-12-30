
package org.firstinspires.ftc.teamcode.TeleopModes;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.AimingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Configurable
@TeleOp(name = "Turret Odometry Test", group = "Tuning")
public class TurretOdometryTest extends OpMode {

    private Follower follower;
    private AimingSubsystem aim;
    private TurretSubsystem turret;

    private TelemetryManager panels;
    private Telemetry testTelemetry;

    // Live PID coefficients
    public static double kP = 0.005;
    public static double kI = 0.0;
    public static double kD = 0.0001;
    public static double kS = 0;

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        follower.setPose(new Pose(
                mainTeleop.DEFAULT_START_X,
                mainTeleop.DEFAULT_START_Y,
                Math.toRadians(mainTeleop.DEFAULT_START_HEADING_DEGREES)
        ));

        aim = new AimingSubsystem(null, null, true);
        turret = new TurretSubsystem(hardwareMap, aim);

        turret.stop();

        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        testTelemetry = panels.getWrapper();

        testTelemetry.addLine("Turret Odometry Test Initialized");
        testTelemetry.addLine("Turret must face straight back at INIT");
        testTelemetry.addLine("Hold GP1 RB to track goal");

        testTelemetry.addData("Start (in, in, deg)", "%.1f, %.1f, %.1f",
                mainTeleop.DEFAULT_START_X,
                mainTeleop.DEFAULT_START_Y,
                mainTeleop.DEFAULT_START_HEADING_DEGREES);

        panels.update(telemetry);
    }

    @Override
    public void init_loop() {

        turret.getEncoderAngle();
        turret.stop();

        aim.update(follower.pose());

        addTelemetry(follower.pose(), false);
    }

    @Override
    public void loop() {

        // Apply live PID coefficients
        turret.setPID(kP, kI, kD);

        // Drivetrain control
        follower.manual(ManualDrive.fieldCentric(
                0.3 * gamepad1.left_stick_y,
                0.3 * gamepad1.left_stick_x,
                -0.3 * gamepad1.right_stick_x,
                follower.pose().heading()
        ));

        follower.update();

        Pose pose = follower.pose();

        // Update aiming calculations
        aim.update(pose);

        boolean valid =
                Double.isFinite(aim.getCombinedTargetHeading())
                        && Double.isFinite(pose.heading());

        boolean tracking = gamepad1.right_bumper && valid;

        // Turret control
        if (tracking) {

            turret.update();

        } else {

            turret.getEncoderAngle();
            turret.stop();
        }

        addTelemetry(pose, tracking);
    }

    private void addTelemetry(Pose pose, boolean tracking) {

        Pose goal = aim.getTargetGoalPose(pose);

        double dx = goal.x() - pose.x();
        double dy = goal.y() - pose.y();

        double distance = aim.getDistanceToGoal(pose);

        double goalBearing = normalizeAngle(
                Math.toDegrees(Math.atan2(dy, dx))
        );

        double robotHeading = Math.toDegrees(pose.heading());

        double desiredTurretHeading = normalizeAngle(
                Math.toDegrees(aim.getCombinedTargetHeading())
                        - robotHeading
        );

        double actualShooterHeading = normalizeAngle(
                robotHeading + turret.getTurretHeading()
        );

        // General information
        testTelemetry.addLine("===== TRACKING =====");

        testTelemetry.addData("Tracking", tracking);
        testTelemetry.addData("At Target", tracking && turret.isAtTarget());

        // Goal information
        testTelemetry.addLine("===== SELECTED GOAL =====");

        testTelemetry.addData("Target Goal", aim.getSelectedGoalName(pose));
        testTelemetry.addData("Goal X", goal.x());
        testTelemetry.addData("Goal Y", goal.y());
        testTelemetry.addData("Distance to goal (in)", "%.2f", distance);
        testTelemetry.addData("Goal Field Bearing", goalBearing);

        // Robot localization
        testTelemetry.addLine("===== ROBOT POSE =====");

        testTelemetry.addData("Robot X", pose.x());
        testTelemetry.addData("Robot Y", pose.y());
        testTelemetry.addData("Robot Heading", robotHeading);

        // Turret positioning
        testTelemetry.addLine("===== TURRET =====");

        testTelemetry.addData("Desired Turret Heading", desiredTurretHeading);
        testTelemetry.addData("Target Heading", turret.getTargetHeading());
        testTelemetry.addData("Current Heading", turret.getTurretHeading());
        testTelemetry.addData("Accumulated Turret Angle", turret.getTurretAccumulatedAngle());
        testTelemetry.addData("Angular Error", turret.getError());
        testTelemetry.addData("Angular Velocity", turret.getAngularVelocity());

        // Actual shooter orientation
        testTelemetry.addData("Actual Shooter Field Heading", actualShooterHeading);
        testTelemetry.addData("Shooter Field Error",
                turret.getAngleError(goalBearing, actualShooterHeading));

        // PID information
        testTelemetry.addLine("===== PID =====");

        testTelemetry.addData("kP", kP);
        testTelemetry.addData("kI", kI);
        testTelemetry.addData("kD", kD);

        testTelemetry.addData("Proportional Output", turret.getProportionalOutput());
        testTelemetry.addData("Integral Output", turret.getIntegralOutput());
        testTelemetry.addData("Derivative Output", turret.getDerivativeOutput());
        testTelemetry.addData("Servo Power", turret.getPower());

        // Encoder information
        testTelemetry.addLine("===== ENCODER =====");

        testTelemetry.addData("Encoder Voltage", turret.getEncoderVoltage());
        testTelemetry.addData("Raw Encoder Angle", turret.getRawEncoderAngle());
        testTelemetry.addData("Accumulated Encoder Angle", turret.getAccumulatedEncoderAngle());

        panels.update(telemetry);
    }

    private double normalizeAngle(double angle) {
        return ((angle % 360.0) + 360.0) % 360.0;
    }

    @Override
    public void stop() {

        if (turret != null) {
            turret.stop();
        }

        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop();
        }
    }
}
