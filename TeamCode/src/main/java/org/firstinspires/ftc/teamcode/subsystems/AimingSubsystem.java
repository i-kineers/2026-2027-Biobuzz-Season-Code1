package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.controllers.Controller;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.utils.Angle;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.function.Supplier;

public class AimingSubsystem {

    // Localization heading follows the intake. The shooter faces the rear.
    private static final double SHOOTER_OFFSET = Math.toRadians(0);
    private static final double AIM_STOP_THRESHOLD = Math.toRadians(1.5);
    private static final double AIM_RESTART_THRESHOLD = Math.toRadians(2.5);
    private double robotHeading = Double.NaN;

    // Goal coordinates use the same field frame as the localization pose.
    private final Pose oppGoalPose = new Pose(84.05, 85);
    private final Pose audienceGoalPose = new Pose(84.05, 55);
    private final Controller headingController;
    private final boolean isBlue;

    private boolean autoAimEnabled = false;
    private double targetHeading = Double.NaN;
    private Boolean previousAudienceSide = null;
    private boolean aimLocked = false;

    private final ElapsedTime autoAimTimer = new ElapsedTime();
    private final ElapsedTime lockHoldTimer = new ElapsedTime();
    private static final long LOCK_HOLD_MS = 100; // must stay locked this long before finishing
    private static final double TURRET_DONE_TOLERANCE_DEG = 1.5;
    // Keep the existing DriveSubsystem constructor call compatible.
    public AimingSubsystem(VisionSubsystem ignoredVision, Controller headingController, boolean isBlue) {
        this.headingController = headingController;
        this.isBlue = isBlue;
    }

    public boolean isEnabled() {
        return autoAimEnabled;
    }

    public void toggle() {
        autoAimEnabled = !autoAimEnabled;
        resetTracking();
    }

    public void stop() {
        autoAimEnabled = false;
        resetTracking();
    }

    public void resetTracking() {
        if (headingController != null) {
            headingController.reset();
        }
        aimLocked = false;
    }

    public void update(Pose robot) {
        robotHeading = robot.heading();

        boolean currentAudienceSide = isAudienceSide(robot);
        if (previousAudienceSide != null && previousAudienceSide != currentAudienceSide) {
            resetTracking();
        }
        previousAudienceSide = currentAudienceSide;

        if (getDistanceToGoal(robot) < 1e-6) {
            targetHeading = Double.NaN;
            return;
        }

        targetHeading = getOdometryTargetHeading(robot, getSelectedGoalPose(robot));
    }

    /** Returns turn power for aiming; the caller must apply it as the drive turn input. */
    public double calculateTurnPower(Pose robot, double angularVelocity) {
        if (getDistanceToGoal(robot) < 1e-6) {
            headingController.reset();
            return 0.0;
        }


        double currentHeading = robot.heading();
        double error = Angle.normalizeSigned(targetHeading - currentHeading);

        double brakingDisplacement = getBrakingDisplacement(angularVelocity);
        double predictedHeading = currentHeading + brakingDisplacement;
        double brakingError = Angle.normalizeSigned(targetHeading - predictedHeading);

        // Stop correcting only when both the current and predicted stopping headings are close.
        // Keep braking when momentum would carry the shooter past the goal.
        if (aimLocked) {
            if (Math.abs(error) > AIM_RESTART_THRESHOLD || Math.abs(brakingError) > AIM_RESTART_THRESHOLD) {
                aimLocked = false;
            } else {
                return 0.0;
            }
        }

        if (Math.abs(error) < AIM_STOP_THRESHOLD && Math.abs(brakingError) < AIM_STOP_THRESHOLD) {

            aimLocked = true;
            headingController.reset();
            return 0.0;
        }

        // Pedro 3 takes the target and the signed error as separate arguments.
        double turnPower = headingController.calculate(targetHeading, brakingError);

        // Ramp down near target for precision
        double maxTurn = Math.abs(error) < Math.toRadians(10) ? 0.2 : 0.4;
        return Math.max(-maxTurn, Math.min(turnPower, maxTurn));
    }

    private double getOdometryTargetHeading(Pose robot, Pose goal) {
        double bearing = Math.atan2(goal.y() - robot.y(), goal.x() - robot.x());
        return Angle.normalize(bearing + SHOOTER_OFFSET);
    }

    /**
     * Uses the odometry pose to point the turret at the goal,
     * and finishes once the turret is on target or the timeout expires.
     */
    public Command autoOPMODETurretAim(long timeoutMs,
                                       Supplier<Pose> poseSupplier,
                                       TurretSubsystem turret) {
        return Command.build()

                .setStart(() -> {
                    autoAimEnabled = true;
                    resetTracking();
                    turret.resetPID();
                    autoAimTimer.reset();
                    lockHoldTimer.reset();
                })

                .setExecute(() -> {
                    // Refreshes targetHeading and robotHeading, which the turret reads
                    update(poseSupplier.get());

                    // No valid target (e.g. standing on the goal): hold still instead of feeding NaN to the turret
                    if (!Double.isFinite(targetHeading)) {
                        turret.stop();
                        lockHoldTimer.reset();
                        return;
                    }

                    turret.update(); // computes its own target from this class's headings

                    if (Math.abs(turret.getError()) > TURRET_DONE_TOLERANCE_DEG) {
                        lockHoldTimer.reset();
                    }
                })

                .setDone(() ->
                        (Double.isFinite(targetHeading)
                                && Math.abs(turret.getError()) <= TURRET_DONE_TOLERANCE_DEG
                                && lockHoldTimer.milliseconds() >= LOCK_HOLD_MS)
                                || autoAimTimer.milliseconds() >= timeoutMs
                )

                .setEnd(endCondition -> {
                    turret.stop();
                    stop();
                });
    }
    private boolean isAudienceSide(Pose robot) {
        return robot.y() < 71;
    }

    private Pose getSelectedGoalPose(Pose robot) {
        return isAudienceSide(robot) ? audienceGoalPose : oppGoalPose;
    }

    private double getBrakingDisplacement(double angularVelocity) {
        // Match Foresight's signed heading braking displacement (omega is radians/sec).
        Vector2D brakeCoefficients = Constants.foresightConfig.headingBrakeCoefficients.get();
        return brakeCoefficients.x() * angularVelocity
                + brakeCoefficients.y() * angularVelocity * Math.abs(angularVelocity);
    }

    /** Returns the odometry target in radians. TurretSubsystem uses this legacy name. */
    public double getCombinedTargetHeading() {
        return targetHeading;
    }

    public double getRobotHeadingRadians() {
        return robotHeading;
    }

    public double getRobotHeadingDegrees() {
        return Math.toDegrees(robotHeading);
    }

    public String getSelectedGoalName(Pose robot) {
        return isAudienceSide(robot) ? "Audience" : "Non-Audience";
    }

    public Pose getTargetGoalPose(Pose robot) {
        return getSelectedGoalPose(robot);
    }

    /** Horizontal distance in inches from the odometry pose to the selected hive. */
    public double getDistanceToGoal(Pose robot) {
        Pose goal = getSelectedGoalPose(robot);
        return Math.hypot(goal.x() - robot.x(), goal.y() - robot.y());
    }

    public void addTelemetry(Telemetry telemetry, Pose robot, double angularVelocity) {
        Pose goal = getSelectedGoalPose(robot);
        boolean isAudienceSide = isAudienceSide(robot);

        double headingError = Angle.normalizeSigned(
                targetHeading - robot.heading()
        );

        double brakingDisplacement = getBrakingDisplacement(angularVelocity);
        double predictedHeading = robot.heading() + brakingDisplacement;

        double brakingError = Angle.normalizeSigned(
                targetHeading - predictedHeading
        );

        telemetry.addLine("===== AUTO AIM =====");

        telemetry.addData("Auto aim enabled", autoAimEnabled);
        telemetry.addData("Aim Locked", aimLocked);
        telemetry.addData("Aim alliance", isBlue ? "BLUE" : "RED");
        telemetry.addData("Field Side", isAudienceSide ? "Audience" : "Non-Audience");

        telemetry.addData("Current shooter heading (deg)",
                Math.toDegrees(Angle.normalize(robot.heading() + SHOOTER_OFFSET)));

        telemetry.addLine("===== TARGETING =====");

        telemetry.addData("Aim goal X, Y", "%.2f, %.2f", goal.x(), goal.y());
        telemetry.addData("Distance to goal (in)", "%.2f", getDistanceToGoal(robot));
        telemetry.addData("Odometry target heading (deg)", "%.2f", Math.toDegrees(targetHeading));

        telemetry.addLine("===== ROTATIONAL CONTROL =====");

        telemetry.addData("Heading Error", "%.2f deg",
                Math.toDegrees(headingError));

        telemetry.addData("Braking Error", "%.2f deg",
                Math.toDegrees(brakingError));

        telemetry.addData("Angular Velocity", "%.2f deg/s",
                Math.toDegrees(angularVelocity));

        telemetry.addData("Braking Displacement", "%.2f deg",
                Math.toDegrees(brakingDisplacement));

        telemetry.addData("Predicted Heading", "%.2f deg",
                Math.toDegrees(Angle.normalize(predictedHeading)));
    }
}
