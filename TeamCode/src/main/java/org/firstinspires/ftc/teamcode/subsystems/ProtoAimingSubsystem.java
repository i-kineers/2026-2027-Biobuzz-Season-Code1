package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.controllers.Controller;
import com.pedropathing.ivy.Command; // use the same Command import as your ShooterSubsystem
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Aims by turning the WHOLE ROBOT (no turret). Uses the heading controller to produce a turn power.
 */
public class ProtoAimingSubsystem {

    // Localization heading follows the intake. The shooter faces the rear.
    private static final double SHOOTER_OFFSET = Math.toRadians(180.0);
    private static final double VISION_WEIGHT = 0.7;
    private static final double VISION_SMOOTHING = 0.2;
    private static final double AIM_STOP_THRESHOLD = Math.toRadians(1.5);
    private static final double AIM_RESTART_THRESHOLD = Math.toRadians(2.5);
    private double robotHeading = Double.NaN;

    // Goal coordinates use the same field frame as the localization pose.
    private final Pose oppGoalPose = new Pose(58.14, 60.56);
    private final Pose audienceGoalPose = new Pose(58.02, 81.77);
    private final VisionSubsystem visionSubsystem;
    private final Controller headingController;
    private final boolean isBlue;

    private boolean autoAimEnabled = false;
    private double cameraTargetHeading = Double.NaN;
    private double visionCorrection = 0.0;
    private double combinedTargetHeading = Double.NaN;
    private Boolean previousAudienceSide = null;
    private boolean aimLocked = false;

    // Auto aim command settings
    private final ElapsedTime autoAimTimer = new ElapsedTime();
    private final ElapsedTime lockHoldTimer = new ElapsedTime();
    private static final long LOCK_HOLD_MS = 100; // must stay locked this long before finishing

    private static final double[] TAG_POSITIONS = {-6.5, -2.75, 2.75, 6.5};

    public ProtoAimingSubsystem(VisionSubsystem visionSubsystem, Controller headingController, boolean isBlue) {
        this.visionSubsystem = visionSubsystem;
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
        headingController.reset();
        visionCorrection = 0.0;
        aimLocked = false;
        lastOmegaHeading = Double.NaN; // restart the turn-rate estimate
    }

    // =========================
    // TURN RATE (computed from heading changes, no follower API needed)
    // =========================

    private double lastOmegaHeading = Double.NaN;
    private long lastOmegaNs = 0;

    /** Robot turn rate in rad/s. Call exactly once per loop. */
    private double estimateAngularVelocity(Pose robot) {
        double heading = robot.heading();
        long now = System.nanoTime();
        double omega = 0.0;

        if (!Double.isNaN(lastOmegaHeading)) {
            double dt = (now - lastOmegaNs) / 1e9;
            if (dt > 1e-3) {
                omega = Angle.normalizeSigned(heading - lastOmegaHeading) / dt;
            }
        }

        lastOmegaHeading = heading;
        lastOmegaNs = now;
        return omega;
    }

    /**
     * Same as the 4-argument version, but the turn rate is computed here from the pose,
     * so you don't need an angular velocity supplier.
     *
     * @param poseSupplier e.g. follower::pose
     * @param turnOutput   e.g. turn -> follower.setTeleOpDrive(0, 0, turn)
     */
    public Command autoOPMODEAim(long timeoutMs,
                                 Supplier<Pose> poseSupplier,
                                 DoubleConsumer turnOutput) {
        return autoOPMODEAim(
                timeoutMs,
                poseSupplier,
                () -> estimateAngularVelocity(poseSupplier.get()),
                turnOutput
        );
    }

    // =========================
    // AUTO COMMAND: AIM BY TURNING THE ROBOT
    // =========================

    /**
     * Reads the AprilTags (fused with odometry), turns the whole robot so the shooter faces the goal,
     * and finishes once aimed or when the timeout expires.
     *
     * @param timeoutMs     max time to spend aiming
     * @param poseSupplier  e.g. follower::pose
     * @param omegaSupplier angular velocity in rad/s
     * @param turnOutput    applies turn power, e.g. turn -> follower.setTeleOpDrive(0, 0, turn, true)
     */
    public Command autoOPMODEAim(long timeoutMs,
                                 Supplier<Pose> poseSupplier,
                                 DoubleSupplier omegaSupplier,
                                 DoubleConsumer turnOutput) {
        return Command.build()

                .setStart(() -> {
                    autoAimEnabled = true;
                    resetTracking();          // clears controller, vision correction, lock
                    autoAimTimer.reset();
                    lockHoldTimer.reset();
                })

                .setExecute(() -> {
                    Pose robot = poseSupplier.get();

                    update(robot);            // reads vision + odometry, builds combinedTargetHeading

                    if (!Double.isFinite(combinedTargetHeading)) {
                        turnOutput.accept(0.0);   // robot is on top of the goal; nothing to aim at
                        return;
                    }

                    turnOutput.accept(calculateTurnPower(robot, omegaSupplier.getAsDouble()));

                    // Restart the hold timer whenever the lock is lost
                    if (!aimLocked) {
                        lockHoldTimer.reset();
                    }
                })

                .setDone(() ->
                        (aimLocked && lockHoldTimer.milliseconds() >= LOCK_HOLD_MS)
                                || autoAimTimer.milliseconds() >= timeoutMs
                )

                .setEnd(endCondition -> {
                    turnOutput.accept(0.0);
                    stop();                   // disables auto aim and resets tracking
                });
    }

    // =========================
    // AUTO COMMAND: AIM BY SENDING A TARGET HEADING
    // =========================

    /**
     * Aims by sending the target heading to the follower instead of a turn power.
     *
     * @param timeoutMs     max time to spend aiming
     * @param poseSupplier  e.g. follower::pose
     * @param headingOutput receives the target heading in radians, e.g. follower::turnTo
     *                      (check that method's signature in your Pedro version)
     */
    public Command autoOPMODEAimHeading(long timeoutMs,
                                        Supplier<Pose> poseSupplier,
                                        DoubleConsumer headingOutput) {
        final double[] lastSent = { Double.NaN };

        return Command.build()

                .setStart(() -> {
                    autoAimEnabled = true;
                    resetTracking();
                    autoAimTimer.reset();
                    lockHoldTimer.reset();
                    lastSent[0] = Double.NaN;
                })

                .setExecute(() -> {
                    Pose robot = poseSupplier.get();
                    update(robot);

                    if (!Double.isFinite(combinedTargetHeading)) {
                        lockHoldTimer.reset();
                        return;
                    }

                    // Only re-send when the target has moved more than 1 degree,
                    // so the follower's heading controller isn't reset every loop
                    if (Double.isNaN(lastSent[0])
                            || Math.abs(Angle.normalizeSigned(combinedTargetHeading - lastSent[0])) > Math.toRadians(1.0)) {
                        headingOutput.accept(combinedTargetHeading);
                        lastSent[0] = combinedTargetHeading;
                    }

                    double error = Angle.normalizeSigned(combinedTargetHeading - robot.heading());
                    if (Math.abs(error) > AIM_STOP_THRESHOLD) {
                        lockHoldTimer.reset();
                    }
                })

                .setDone(() ->
                        (Double.isFinite(combinedTargetHeading)
                                && lockHoldTimer.milliseconds() >= LOCK_HOLD_MS)
                                || autoAimTimer.milliseconds() >= timeoutMs
                )

                .setEnd(endCondition -> stop());
    }

    // =========================
    // AIMING MATH
    // =========================

    public void update(Pose robot) {
        robotHeading = robot.heading();

        boolean currentAudienceSide = isAudienceSide(robot);
        if (previousAudienceSide != null && previousAudienceSide != currentAudienceSide) {
            resetTracking();
        }
        previousAudienceSide = currentAudienceSide;

        visionSubsystem.update();
        cameraTargetHeading = calculateMidpointAngle(robot, currentAudienceSide);

        Pose goal = getSelectedGoalPose(robot);

        double dx = goal.x() - robot.x();
        double dy = goal.y() - robot.y();

        if (Math.hypot(dx, dy) < 1e-6) {
            combinedTargetHeading = Double.NaN;
            return;
        }

        combinedTargetHeading = combineTargetHeadings(getOdometryTargetHeading(robot, goal));
    }

    /** Returns turn power for aiming; the caller must apply it as the drive turn input. */
    public double calculateTurnPower(Pose robot, double angularVelocity) {
        Pose currentGoalPose = getSelectedGoalPose(robot);

        double dx = currentGoalPose.x() - robot.x();
        double dy = currentGoalPose.y() - robot.y();
        if (Math.hypot(dx, dy) < 1e-6) {
            headingController.reset();
            return 0.0;
        }

        double targetHeading = combinedTargetHeading;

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

    private double combineTargetHeadings(double odometryHeading) {
        if (Double.isFinite(cameraTargetHeading)) {

            // Convert Limelight heading to radians
            double visionHeading = Math.toRadians(
                    cameraTargetHeading
            );

            // Calculate difference between the two systems
            double correction = Angle.normalizeSigned(
                    visionHeading - odometryHeading
            );

            // Smooth the vision correction
            visionCorrection = Angle.normalizeSigned(visionCorrection + VISION_SMOOTHING * Angle.normalizeSigned(correction - visionCorrection));

        } else {

            // Gradually return to odometry-only aiming
            visionCorrection *= 0.95;
        }

        // Combine odometry and vision
        return Angle.normalize(odometryHeading + VISION_WEIGHT * visionCorrection);
    }


    private double calculateMidpointAngle(Pose robot, boolean isAudienceSide) {

        double robotHeading = robot.heading();
        double shooterHeading = robotHeading + SHOOTER_OFFSET;

        double[] angles = visionSubsystem.getTagAngles(isAudienceSide, isBlue);

        if (angles == null || angles.length != TAG_POSITIONS.length) {
            return Double.NaN;
        }

        double[] cotangents = new double[angles.length];

        double sumPosition = 0.0;
        double sumCotangent = 0.0;

        int validTags = 0;
        double viewingSide = 0.0;

        // Step 1: Convert angles and calculate sums
        for (int i = 0; i < angles.length; i++) {

            cotangents[i] = Double.NaN;

            if (!Double.isFinite(angles[i])) {
                continue;
            }

            double theta = shooterHeading - Math.toRadians(angles[i]);

            double sin = Math.sin(theta);

            // Reject unstable angles
            if (Math.abs(sin) < 1e-6) {
                continue;
            }

            // Determine which side of the hive we are viewing
            if (viewingSide == 0.0) {
                viewingSide = Math.signum(sin);
            } else if (viewingSide != Math.signum(sin)) {
                return Double.NaN;
            }

            // Calculate cotangent
            double cotangent = Math.cos(theta) / sin;

            cotangents[i] = cotangent;

            sumPosition += TAG_POSITIONS[i];
            sumCotangent += cotangent;

            validTags++;
        }

        // At least two AprilTags are required
        if (validTags < 2) {
            return Double.NaN;
        }

        // Step 2: Calculate averages
        double meanPosition = sumPosition / validTags;
        double meanCotangent = sumCotangent / validTags;

        double numerator = 0.0;
        double denominator = 0.0;

        // Step 3: Calculate regression slope
        for (int i = 0; i < angles.length; i++) {

            if (!Double.isFinite(cotangents[i])) {
                continue;
            }

            double positionDifference =
                    TAG_POSITIONS[i] - meanPosition;

            double cotangentDifference =
                    cotangents[i] - meanCotangent;

            numerator += positionDifference * cotangentDifference;

            denominator += positionDifference * positionDifference;
        }

        if (denominator < 1e-6) {
            return Double.NaN;
        }

        double slope = numerator / denominator;

        // Step 4: Calculate regression intercept
        double intercept = meanCotangent - slope * meanPosition;

        if (!Double.isFinite(intercept)) {
            return Double.NaN;
        }

        // Step 5: Calculate angle toward hive center
        double midpoint = Math.atan2(1.0, intercept);

        // Step 6: Correct for opposite viewing side
        if (viewingSide < 0.0) {
            midpoint += Math.PI;
        }

        // Step 7: Convert to desired robot heading
        double targetHeading = midpoint + SHOOTER_OFFSET;

        return Math.toDegrees(Angle.normalize(targetHeading));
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

    public double getCombinedTargetHeading() {
        return combinedTargetHeading;
    }

    public double getVisionTargetHeading() {
        return cameraTargetHeading;
    }

    public boolean isVisionAvailable() {
        return Double.isFinite(cameraTargetHeading);
    }

    public double getRobotHeadingRadians() {
        return robotHeading;
    }

    public double getRobotHeadingDegrees() {
        return Math.toDegrees(robotHeading);
    }

    public void addTelemetry(Telemetry telemetry, Pose robot, double angularVelocity) {
        Pose goal = getSelectedGoalPose(robot);
        boolean isAudienceSide = isAudienceSide(robot);

        double headingError = Angle.normalizeSigned(
                combinedTargetHeading - robot.heading()
        );

        double brakingDisplacement = getBrakingDisplacement(angularVelocity);
        double predictedHeading = robot.heading() + brakingDisplacement;

        double brakingError = Angle.normalizeSigned(
                combinedTargetHeading - predictedHeading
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
        telemetry.addData("Aim target intake heading (deg)", Math.toDegrees(getOdometryTargetHeading(robot, goal)));
        telemetry.addData("Vision Target", "%.2f", cameraTargetHeading);
        telemetry.addData("Combined Target", "%.2f", Math.toDegrees(combinedTargetHeading));

        telemetry.addData("Vision Available",
                Double.isFinite(cameraTargetHeading));

        double correctionDegrees = Math.toDegrees(visionCorrection);
        telemetry.addData("Smoothed Vision Correction", "%.2f", correctionDegrees);

        telemetry.addData("Applied Vision Correction", "%.2f",
                VISION_WEIGHT * correctionDegrees);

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

        visionSubsystem.addTelemetry(telemetry, isAudienceSide, isBlue);
    }
}