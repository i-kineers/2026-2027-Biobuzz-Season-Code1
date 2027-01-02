package org.firstinspires.ftc.teamcode.TeleopModes;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Configurable
@TeleOp(name = "Turret PID Tuner", group = "Tuning")
public class TurretPIDTuner extends OpMode {

    private TurretSubsystem turret;
    private TelemetryManager panels;
    private Telemetry tunerTelemetry;

    // Live configurable PID values
    public static double kP = 0.01;
    public static double kI = 0.001;
    public static double kD = 0.0001;

    public static double kS = 0;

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

        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        tunerTelemetry = panels.getWrapper();

        pidEnabled = false;
        turret.stop();

        tunerTelemetry.addLine("Turret PID Tuner Initialized");
        tunerTelemetry.addLine("Position turret near its center");
        panels.update(telemetry);
    }

    @Override
    public void init_loop() {

        // Read encoder without enabling PID
        turret.getEncoderAngle();

        // Keep servo stopped
        turret.stop();

        // Display telemetry before pressing START
        addTelemetry();
    }

    @Override
    public void start() {

        timer.reset();
        turret.resetPID();

        pidEnabled = false;
        previousA = gamepad1.a;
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

        // Center position
        if (gamepad1.dpad_up) {
            TARGET_HEADING = 180.0;
        }

        // Right testing position
        if (gamepad1.dpad_right) {
            TARGET_HEADING = TEST_ANGLE;
        }

        // Left testing position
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

        // Debug status
        tunerTelemetry.addData(
                "DEBUG", "Telemetry Running");

        // General information
        tunerTelemetry.addData(
                "PID Enabled", pidEnabled);

        tunerTelemetry.addData(
                "Time (s)", timer.seconds());

        // PID coefficients
        tunerTelemetry.addData("kP", kP);
        tunerTelemetry.addData("kI", kI);
        tunerTelemetry.addData("kD", kD);

        // Heading data
        tunerTelemetry.addData(
                "Target Heading",
                turret.getTargetHeading());

        tunerTelemetry.addData(
                "Current Heading",
                turret.getTurretHeading());

        tunerTelemetry.addData(
                "Accumulated Turret Angle",
                turret.getTurretAccumulatedAngle());

        tunerTelemetry.addData(
                "Angular Error",
                turret.getError());

        // Servo data
        tunerTelemetry.addData(
                "Servo Power",
                turret.getPower());

        // Encoder debugging
        tunerTelemetry.addData(
                "Encoder Voltage",
                turret.getEncoderVoltage());

        tunerTelemetry.addData(
                "Raw Encoder Angle",
                turret.getRawEncoderAngle());

        tunerTelemetry.addData(
                "Accumulated Encoder Angle",
                turret.getAccumulatedEncoderAngle());

        // PID data
        tunerTelemetry.addData(
                "Integral",
                turret.getIntegral());

        tunerTelemetry.addData(
                "At Target",
                Math.abs(turret.getError()) <= 1.0);

        // Send to Panels and Driver Station
        panels.update(telemetry);
    }

    @Override
    public void stop() {

        pidEnabled = false;
        turret.stop();
    }
}
