
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class TurretSubsystem {

    private final AimingSubsystem aim;

    // Hardware
    private final CRServo turret;
    private final AnalogInput encoder;

    // Encoder Values
    private double voltage = 0.0;
    private double angle = 0.0;
    private double previousAngle = 0.0;
    private double deltaAngle = 0.0;
    private double accumulatedAngle = 0.0;

    private final double MAX_VOLTAGE_OUTPUT = 3.2;
    private final double GEAR_RATIO = 2.75;

    // Angular Velocity
    private double angularVelocity = 0.0;
    private double rawAngularVelocity = 0.0;

    private final double VELOCITY_FILTER_TIME = 0.03;

    private final ElapsedTime encoderTimer = new ElapsedTime();

    // PID Coefficients
    private double kP = 0.01;
    private double kI = 0.001;
    private double kD = 0.00008;
    private double kFPositive = 0;
    private double kFNegative = 0;

    // PID Variables
    private double integral = 0.0;
    private double previousError = 0.0;
    private double derivative = 0.0;

    private double proportionalOutput = 0.0;
    private double integralOutput = 0.0;
    private double derivativeOutput = 0.0;

    private double targetHeading = 0.0;
    private double power = 0.0;

    // Controller Limits
    private final double MAX_POWER = 1.0;
    private final double TOLERANCE = 1.0;
    private final double VELOCITY_TOLERANCE = 5.0;
    private final double INTEGRAL_LIMIT = 100.0;

    private final ElapsedTime timer = new ElapsedTime();
    private boolean firstUpdate = true;

    public TurretSubsystem(HardwareMap hardwareMap, AimingSubsystem aimingSubsystem) {
        this.aim = aimingSubsystem;

        turret = hardwareMap.get(CRServo.class, "turret");
        encoder = hardwareMap.get(AnalogInput.class, "encoder");

        turret.setDirection(CRServo.Direction.REVERSE);
        turret.setPower(0.0);

        // Initialize the encoder at the current physical position.
        voltage = encoder.getVoltage();
        angle = (voltage / MAX_VOLTAGE_OUTPUT) * 360.0;

        previousAngle = angle;
        accumulatedAngle = 0.0;

        encoderTimer.reset();
        resetPID();
    }

    public TurretSubsystem(HardwareMap hardwareMap) {
        this(hardwareMap, null);
    }

    public void update() {

        // Update encoder position and angular velocity.
        getEncoderAngle();

        double currentHeading = getTurretHeading();

        // Automatic aiming.
        if (aim != null && aim.isEnabled()) {

            double aimingHeading = Math.toDegrees(
                    aim.getCombinedTargetHeading()
            );

            double robotHeading = aim.getRobotHeadingDegrees();

            // Prevent invalid headings from reaching the controller.
            if (!Double.isFinite(aimingHeading)
                    || !Double.isFinite(robotHeading)) {

                stop();
                return;
            }

            double desiredTurretHeading = aimingHeading - robotHeading;

            setTargetHeading(desiredTurretHeading);
        }

        // Calculate the shortest angular error.
        double error = getAngleError(targetHeading, currentHeading);

        // Calculate PID output.
        power = calculatePID(error);

        // Stop only when position AND velocity are within tolerance.
        if (isAtTarget()) {
            power = 0.0;
            integral = 0.0;
            integralOutput = 0.0;
        }

        turret.setPower(power);
    }

    public double calculatePID(double error) {

        double dt = timer.seconds();
        timer.reset();

        // Proportional control.
        proportionalOutput = kP * error;

        // Derivative on measurement.
        // Opposes the physical movement of the turret.
        derivative = -angularVelocity;
        derivativeOutput = kD * derivative;

        // Integral control with windup protection.
        if (kI == 0.0) {

            integral = 0.0;

        } else if (!firstUpdate && dt > 0.0001 && dt < 0.1) {

            double candidateIntegral = Range.clip(
                    integral + error * dt,
                    -INTEGRAL_LIMIT,
                    INTEGRAL_LIMIT
            );

            double candidateOutput =
                    proportionalOutput
                            + kI * candidateIntegral
                            + derivativeOutput;

            // Only accumulate integral if it does not worsen saturation.
            if (Math.abs(candidateOutput) <= MAX_POWER
                    || (candidateOutput > MAX_POWER && kI * error < 0)
                    || (candidateOutput < -MAX_POWER && kI * error > 0)) {

                integral = candidateIntegral;
            }
        }

        integralOutput = kI * integral;

        firstUpdate = false;
        previousError = error;

        double output = proportionalOutput
                + integralOutput
                + derivativeOutput;

        if (Math.abs(error) > TOLERANCE) {
            if (output > 0) {
                output = Math.max(output, kFPositive);
            } else if (output < 0) {
                output = Math.min(output, -kFNegative);
            }
        }

        return Range.clip(output, -MAX_POWER, MAX_POWER);
    }

    public void resetPID() {

        integral = 0.0;
        previousError = 0.0;
        derivative = 0.0;

        proportionalOutput = 0.0;
        integralOutput = 0.0;
        derivativeOutput = 0.0;

        firstUpdate = true;
        timer.reset();
    }

    public void stop() {

        power = 0.0;
        turret.setPower(0.0);

        resetPID();
    }

    public void setPID(double kP, double kI, double kD) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
    }

    public void setServo(double power) {
        turret.setPower(power);
    }

    public double getPower() {
        return power;
    }

    public double getTargetHeading() {
        return targetHeading;
    }

    public double getError() {
        return getAngleError(targetHeading, getTurretHeading());
    }

    public double getRawEncoderAngle() {
        return angle;
    }

    public double getEncoderVoltage() {
        return voltage;
    }

    public double getAccumulatedEncoderAngle() {
        return accumulatedAngle;
    }

    public double getIntegral() {
        return integral;
    }

    public double getDerivative() {
        return derivative;
    }

    public double getAngularVelocity() {
        return angularVelocity;
    }

    public double getRawAngularVelocity() {
        return rawAngularVelocity;
    }

    public double getProportionalOutput() {
        return proportionalOutput;
    }

    public double getIntegralOutput() {
        return integralOutput;
    }

    public double getDerivativeOutput() {
        return derivativeOutput;
    }

    public boolean isAtTarget() {

        return Math.abs(getError()) <= TOLERANCE
                && Math.abs(angularVelocity) <= VELOCITY_TOLERANCE;
    }

    public void setTargetHeading(double targetHeading) {

        if (!Double.isFinite(targetHeading)) {
            return;
        }

        this.targetHeading = normalizeAngle(targetHeading);
    }

    private double normalizeAngle(double angle) {
        return ((angle % 360.0) + 360.0) % 360.0;
    }

    public double getAngleError(double target, double current) {

        double error = normalizeAngle(target - current);

        if (error > 180.0) {
            error -= 360.0;
        }

        return error;
    }

    public double getEncoderAngle() {

        // Measure the time between actual encoder readings.
        double dt = encoderTimer.seconds();
        encoderTimer.reset();

        // Read encoder voltage.
        voltage = encoder.getVoltage();

        angle = (voltage / MAX_VOLTAGE_OUTPUT) * 360.0;

        // Calculate encoder movement.
        deltaAngle = angle - previousAngle;

        // Handle encoder voltage wrapping.
        if (deltaAngle > 180.0) {
            deltaAngle -= 360.0;
        } else if (deltaAngle < -180.0) {
            deltaAngle += 360.0;
        }

        previousAngle = angle;

        // Accumulate continuous encoder rotation.
        accumulatedAngle -= deltaAngle;

        // Calculate actual turret angular velocity.
        if (dt > 0.0001 && dt < 0.1) {

            rawAngularVelocity =
                    (deltaAngle / GEAR_RATIO) / dt;

            // Time-based low-pass filter.
            double alpha = dt / (VELOCITY_FILTER_TIME + dt);

            angularVelocity += alpha
                    * (rawAngularVelocity - angularVelocity);

        } else {

            rawAngularVelocity = 0.0;
            angularVelocity = 0.0;
        }

        return accumulatedAngle;
    }

    public double getTurretAccumulatedAngle() {
        return accumulatedAngle / GEAR_RATIO;
    }

    public double getTurretHeading() {
        return normalizeAngle(getTurretAccumulatedAngle());
    }

    public void addTelemetry(Telemetry telemetry) {

        telemetry.addLine("===== TURRET =====");

        // Encoder Data
        telemetry.addLine("--- Encoder ---");

        telemetry.addData("Encoder Voltage", "%.3f V", voltage);
        telemetry.addData("Raw Encoder Angle", "%.2f deg", angle);
        telemetry.addData("Encoder Delta Angle", "%.2f deg", deltaAngle);
        telemetry.addData("Accumulated Encoder Angle", "%.2f deg", accumulatedAngle);

        // Turret Position Data
        telemetry.addLine("--- Turret Position ---");

        telemetry.addData("Turret Heading", "%.2f deg", getTurretHeading());
        telemetry.addData("Accumulated Turret Angle", "%.2f deg", getTurretAccumulatedAngle());
        telemetry.addData("Target Heading", "%.2f deg", targetHeading);
        telemetry.addData("Heading Error", "%.2f deg", getError());
        telemetry.addData("At Target", isAtTarget());

        // Angular Velocity
        telemetry.addLine("--- Angular Velocity ---");

        telemetry.addData("Raw Angular Velocity", "%.2f deg/s", rawAngularVelocity);
        telemetry.addData("Angular Velocity", "%.2f deg/s", angularVelocity);

        // PID Data
        telemetry.addLine("--- PID Controller ---");

        telemetry.addData("kP", kP);
        telemetry.addData("kI", kI);
        telemetry.addData("kD", kD);

        telemetry.addData("Integral", "%.4f", integral);
        telemetry.addData("Derivative", "%.4f", derivative);
        telemetry.addData("Previous Error", "%.2f deg", previousError);

        telemetry.addData("Proportional Output", "%.4f", proportionalOutput);
        telemetry.addData("Integral Output", "%.4f", integralOutput);
        telemetry.addData("Derivative Output", "%.4f", derivativeOutput);

        // Servo Data
        telemetry.addLine("--- Servo ---");

        telemetry.addData("Servo Power", "%.3f", power);
        telemetry.addData("Maximum Power", MAX_POWER);
        telemetry.addData("Power Saturated", Math.abs(power) >= MAX_POWER);
    }
}
