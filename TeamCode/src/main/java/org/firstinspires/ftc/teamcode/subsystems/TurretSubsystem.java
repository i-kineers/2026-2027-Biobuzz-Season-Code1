package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class TurretSubsystem {

    private final AimingSubsystem aim;

    // Declaring hardware variables...
    private CRServo turret;
    private AnalogInput encoder;

    // Encoder Values
    private double voltage;
    private double angle;
    private double previousAngle = 0.0;
    private double deltaAngle = 0.0;
    private double accumulatedAngle = 0.0;
    private final double MAX_VOLTAGE_OUTPUT = 3.2;

    private final double GEAR_RATIO = 2.75;

    private double turretAngle = 0.0;

    // PID Variables
    private double kP = 0.015;
    private double kI = 0.0;
    private double kD = 0.0;

    private double integral = 0.0;
    private double previousError = 0.0;

    private double targetHeading = 0.0;
    private double power = 0.0;

    private final double MAX_POWER = 1;
    private final double TOLERANCE = 1.0;

    private final ElapsedTime timer = new ElapsedTime();
    private boolean firstUpdate = true;

    public TurretSubsystem(HardwareMap hardwareMap, AimingSubsystem aimingSubsystem) {
        this.aim = aimingSubsystem;

        turret = hardwareMap.get(CRServo.class, "turret");
        encoder = hardwareMap.get(AnalogInput.class, "encoder");

        turret.setDirection(CRServo.Direction.REVERSE);

        previousAngle = (encoder.getVoltage() / MAX_VOLTAGE_OUTPUT) * 360.0;
    }

    public TurretSubsystem(HardwareMap hardwareMap) {
        this(hardwareMap, null);
    }

    public void update() {
        getEncoderAngle();

        double currentHeading = getTurretHeading();

        if (aim != null) {
            double aimingHeading = Math.toDegrees(
                    aim.getCombinedTargetHeading()
            );

            double robotHeading = aim.getRobotHeadingDegrees();

            double desiredTurretHeading = aimingHeading - robotHeading;

            setTargetHeading(desiredTurretHeading);
        }

        double error = getAngleError(
                targetHeading, currentHeading
        );

        power = calculatePID(error);

        if (Math.abs(error) <= TOLERANCE) {
            power = 0.0;
            integral = 0.0;
        }

        turret.setPower(power);
    }

    public double calculatePID(double error) {
        double dt = timer.seconds();
        timer.reset();

        double derivative = 0.0;

        if (!firstUpdate && dt > 0.0001 && dt < 0.1) {
            integral += error * dt;
            derivative = (error - previousError) / dt;
        }

        firstUpdate = false;
        previousError = error;

        double output = (kP * error)
                + (kI * integral)
                + (kD * derivative);

        return Range.clip(output, -MAX_POWER, MAX_POWER);
    }

    public void resetPID() {
        integral = 0.0;
        previousError = 0.0;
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

    public void setTargetHeading(double targetHeading) {
        this.targetHeading = ((targetHeading % 360) + 360) % 360;
    }

    public double getAngleError(double target, double current) {
        double error = target - current;

        if (error > 180) {
            error -= 360;
        } else if (error < -180) {
            error += 360;
        }

        return error;
    }

    public double getEncoderAngle() {
        voltage = encoder.getVoltage();
        angle = (voltage / MAX_VOLTAGE_OUTPUT) * 360.0;

        deltaAngle = angle - previousAngle;

        if (deltaAngle > 180) {
            deltaAngle -= 360;
        } else if (deltaAngle < -180) {
            deltaAngle += 360;
        }

        previousAngle = angle;

        accumulatedAngle += deltaAngle;

        return accumulatedAngle;
    }

    public double getTurretAccumulatedAngle() {
        return accumulatedAngle / GEAR_RATIO;
    }

    public double getTurretHeading() {
        return ((getTurretAccumulatedAngle() % 360) + 360) % 360;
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
        telemetry.addData("At Target", Math.abs(getError()) <= TOLERANCE);

        // PID Data
        telemetry.addLine("--- PID Controller ---");
        telemetry.addData("kP", kP);
        telemetry.addData("kI", kI);
        telemetry.addData("kD", kD);
        telemetry.addData("Integral", "%.4f", integral);
        telemetry.addData("Previous Error", "%.2f deg", previousError);

        // Servo Data
        telemetry.addLine("--- Servo ---");
        telemetry.addData("Servo Power", "%.3f", power);
        telemetry.addData("Maximum Power", MAX_POWER);
        telemetry.addData("Power Saturated", Math.abs(power) >= MAX_POWER);
    }
}
