package org.firstinspires.ftc.teamcode.TeleopModes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "TN Encoder Test", group = "Calibration")
public class MelonboticsEncoderTN extends OpMode {

    private DcMotor motor;

    private final ElapsedTime windowTimer = new ElapsedTime();

    private int previousPosition;
    private int deltaPosition;
    private double accumulatedDelta;
    private double rpm;

    private static final double COUNTS_PER_REV = 4096;
    private static final double WINDOW_SECONDS = 0.5;

    @Override
    public void init() {
        motor = hardwareMap.get(DcMotor.class, "motor");

        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void start() {
        previousPosition = motor.getCurrentPosition();
        accumulatedDelta = 0;
        windowTimer.reset();
    }

    @Override
    public void loop() {
        double motorPower = -gamepad1.left_stick_y * 0.3;
        motor.setPower(motorPower);

        // Read quadrature position (multi-turn, no wrap)
        int position = motor.getCurrentPosition();
        deltaPosition = position - previousPosition;

        // Accumulate over the window
        accumulatedDelta += deltaPosition;

        if (windowTimer.seconds() >= WINDOW_SECONDS) {
            double elapsed = windowTimer.seconds();
            rpm = (accumulatedDelta / COUNTS_PER_REV) * (60.0 / elapsed);

            accumulatedDelta = 0;
            windowTimer.reset();
        }

        previousPosition = position;

        telemetry.addData("Motor Power", "%.2f", motorPower);
        telemetry.addData("Position (counts)", position);
        telemetry.addData("Position (deg)", position / COUNTS_PER_REV * 360.0);
        telemetry.addData("RPM", "%.1f", rpm);
        telemetry.update();
    }

    @Override
    public void stop() {
        motor.setPower(0);
    }
}