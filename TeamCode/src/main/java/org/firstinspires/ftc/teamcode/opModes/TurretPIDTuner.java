package org.firstinspires.ftc.teamcode.opModes;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Configurable
@TeleOp(name = "Turret PID Tuner", group = "Tuning")
public class TurretPIDTuner extends OpMode {

    private TurretSubsystem turret;
    private TelemetryManager panelsTelemetry;

    // Live configurable PID values
    public static double kP = 0.015;
    public static double kI = 0.0;
    public static double kD = 0.0;

    // Live configurable target
    public static double TARGET_HEADING = 0.0;
    public static double TEST_ANGLE = 20.0;

    // State
    private boolean pidEnabled = false;
    private boolean previousA = false;

    // Timing
    private final ElapsedTime timer = new ElapsedTime();

    @Override
    public void init() {
        turret = new TurretSubsystem(hardwareMap);

        panelsTelemetry =
                PanelsTelemetry.INSTANCE.getTelemetry();

        pidEnabled = false;
        turret.stop();

        telemetry.addLine("Turret PID Tuner Initialized");
        telemetry.addLine("Position turret near its center");
        telemetry.update();
    }

    @Override
    public void start() {
        timer.reset();
        turret.resetPID();
        pidEnabled = false;
    }

    @Override
    public void loop() {

        // Apply live PID coefficients
        turret.setPID(kP, kI, kD);

        // Toggle PID using A
        if (gamepad1.a && !previousA) {
            pidEnabled = !pidEnabled;
            turret.resetPID();
        }

        previousA = gamepad1.a;

        // Emergency stop
        if (gamepad1.b) {
            pidEnabled = false;
        }

        // Preset testing positions
        if (gamepad1.dpad_up) {
            TARGET_HEADING = 0.0;
        }

        if (gamepad1.dpad_right) {
            TARGET_HEADING = TEST_ANGLE;
        }

        if (gamepad1.dpad_left) {
            TARGET_HEADING = 360.0 - TEST_ANGLE;
        }

        // Update target heading
        turret.setTargetHeading(TARGET_HEADING);

        // PID control
        if (pidEnabled) {
            turret.update();
        } else {
            turret.getEncoderAngle();
            turret.stop();
        }

        // Send telemetry
        addTelemetry();
    }

    private void addTelemetry() {

        panelsTelemetry.addData(
                "PID Enabled", pidEnabled);

        panelsTelemetry.addData(
                "Time (s)", timer.seconds());

        // PID coefficients
        panelsTelemetry.addData("kP", kP);
        panelsTelemetry.addData("kI", kI);
        panelsTelemetry.addData("kD", kD);

        // Heading data
        panelsTelemetry.addData(
                "Target Heading",
                turret.getTargetHeading());

        panelsTelemetry.addData(
                "Current Heading",
                turret.getTurretHeading());

        panelsTelemetry.addData(
                "Accumulated Turret Angle",
                turret.getTurretAccumulatedAngle());

        panelsTelemetry.addData(
                "Angular Error",
                turret.getError());

        // Servo data
        panelsTelemetry.addData(
                "Servo Power",
                turret.getPower());

        // Encoder data
        panelsTelemetry.addData(
                "Encoder Voltage",
                turret.getEncoderVoltage());

        panelsTelemetry.addData(
                "Raw Encoder Angle",
                turret.getRawEncoderAngle());

        panelsTelemetry.addData(
                "Accumulated Encoder Angle",
                turret.getAccumulatedEncoderAngle());

        // PID data
        panelsTelemetry.addData(
                "Integral",
                turret.getIntegral());

        panelsTelemetry.addData(
                "At Target",
                Math.abs(turret.getError()) <= 1.0);

        // Send to Panels and Driver Station
        panelsTelemetry.update(telemetry);
    }

    @Override
    public void stop() {
        turret.stop();
    }
}