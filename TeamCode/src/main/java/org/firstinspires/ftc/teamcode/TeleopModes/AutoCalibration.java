package org.firstinspires.ftc.teamcode.TeleopModes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

/** Measures voltage-normalized feedforward at the two production shooter speeds. */
@TeleOp(name = "Flywheel kF Calibration", group = "Calibration")
public class AutoCalibration extends LinearOpMode {

    private static final double VOLTAGE_REFERENCE = 12.0;
    private static final double TEST_SECONDS = 12.0;
    private static final double SAMPLE_SECONDS = 2.0;

    private DcMotorEx flywheel;
    private VoltageSensor batteryVoltageSensor;

    @Override
    public void runOpMode() {
        // Match the hardware, direction, and encoder mode used by ShooterSubsystem.
        Servo gate = hardwareMap.get(Servo.class, "gate");
        gate.setPosition(0.0);
        flywheel = hardwareMap.get(DcMotorEx.class, "shooter");
        flywheel.setPower(0.0);

        try {
            flywheel.setDirection(DcMotor.Direction.REVERSE);
            flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

            telemetry.addLine("--- Flywheel Calibration Tool ---");
            telemetry.addLine("Ensure the wheel is clear and use a fresh battery.");
            telemetry.addLine("Press START to begin sequence.");
            telemetry.update();
            waitForStart();
            if (isStopRequested()) return;

            CalibrationResult low = performTest(ShooterSubsystem.LOW_TARGET_TPS, "LOW SPEED");
            if (low == null) return;

            telemetry.addLine("Cooling down for 3 seconds...");
            telemetry.update();
            sleep(3000);
            if (!opModeIsActive()) return;

            CalibrationResult high = performTest(ShooterSubsystem.HIGH_TARGET_TPS, "HIGH SPEED");
            if (high == null) return;
            if (high.tps <= low.tps) {
                calibrationError("High-speed TPS must exceed low-speed TPS. Check the encoder and battery.");
                return;
            }

            while (opModeIsActive()) {
                telemetry.addLine("--- CALIBRATION RESULTS ---");
                telemetry.addData("kF_LOW", "%.6f", low.kF);
                telemetry.addData("Low measured TPS", "%.1f", low.tps);
                telemetry.addData("kF_HIGH", "%.6f", high.kF);
                telemetry.addData("High measured TPS", "%.1f", high.tps);
                telemetry.addLine("Copy only kF_LOW and kF_HIGH into ShooterSubsystem.");
                telemetry.addLine("Press STOP to exit.");
                telemetry.update();
                idle();
            }
        } finally {
            flywheel.setPower(0.0);
            gate.setPosition(0.0);
        }
    }

    private CalibrationResult performTest(double targetTPS, String label) {
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime stable = new ElapsedTime();
        double previousTime = 0.0;
        double appliedVolts = 0.0;
        double voltsSum = 0.0;
        double tpsSum = 0.0;
        int samples = 0;

        try {
            while (opModeIsActive() && timer.seconds() < TEST_SECONDS) {
                double voltage = batteryVoltageSensor.getVoltage();
                if (!Double.isFinite(voltage) || voltage <= 0.0) {
                    calibrationError("Invalid battery voltage.");
                    return null;
                }

                double tps = flywheel.getVelocity();
                if (Double.isNaN(tps) || Double.isInfinite(tps)) {
                    calibrationError("Encoder velocity is invalid.");
                    return null;
                }
                double now = timer.seconds();
                double dt = Math.min(now - previousTime, 0.1);
                previousTime = now;
                double error = targetTPS - tps;
                // Integrate speed error independently of the kF values being measured.
                appliedVolts = Math.max(0, Math.min(voltage, appliedVolts + 0.004 * error * dt));
                flywheel.setPower(appliedVolts / voltage);

                if (Math.abs(error) > 30 || appliedVolts >= voltage) {
                    stable.reset();
                    voltsSum = tpsSum = 0.0;
                    samples = 0;
                } else if (stable.seconds() >= 1.0) {
                    voltsSum += appliedVolts;
                    tpsSum += tps;
                    samples++;
                    if (stable.seconds() >= 1.0 + SAMPLE_SECONDS && samples >= 10) {
                        return new CalibrationResult(tpsSum / samples,
                                voltsSum / (VOLTAGE_REFERENCE * tpsSum));
                    }
                }

                telemetry.addData("Phase", label);
                telemetry.addData("Target TPS", targetTPS);
                telemetry.addData("Applied Volts", appliedVolts);
                telemetry.addData("Battery Volts", voltage);
                telemetry.addData("Current TPS", tps);
                telemetry.update();
                idle();
            }

            if (opModeIsActive()) {
                calibrationError("Could not hold " + targetTPS + " TPS. Check battery and encoder.");
            }
            return null;
        } finally {
            flywheel.setPower(0.0);
        }
    }

    private void calibrationError(String message) {
        telemetry.addData("Calibration failed", message);
        telemetry.update();
    }

    private static class CalibrationResult {
        final double tps;
        final double kF;

        CalibrationResult(double tps, double kF) {
            this.tps = tps;
            this.kF = kF;
        }
    }
}
